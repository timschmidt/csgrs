macro_rules! strict_segment {
    ($start:expr, $end:expr $(,)?) => {
        LinePathSegment::new($start, $end, hyperlimit::PredicatePolicy::STRICT)
            .expect("strict benchmark segment bounds")
    };
    ($start:expr, $end:expr, $policy:expr $(,)?) => {
        LinePathSegment::new($start, $end, $policy)
    };
}

macro_rules! strict_new {
    ($type:ty; $($argument:expr),+ $(,)?) => {
        <$type>::new(
            $($argument,)*
            hyperlimit::PredicatePolicy::STRICT,
        )
    };
}

macro_rules! strict_drilled_via {
    ($($argument:expr),+ $(,)?) => {
        PcbViaStack::with_drill(
            $($argument,)*
            hyperlimit::PredicatePolicy::STRICT,
        )
    };
}

use criterion::{Criterion, black_box, criterion_group, criterion_main};
use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    ArcDirection, BeadFillAxis, BezierParameter, CardinalPoint, CardinalRotation, CircularArc,
    CubicBezier, CubicPythagoreanHodograph, ExplicitCircularArc, FeedPathElement,
    HigherOrderBezier, JerkRampPhaseProposal, JerkRampSpanProposal, LinePathSegment,
    LookaheadFeedSchedule, MeanderKeepout, MeanderObstacle, MeanderPlacementCandidate, NetId,
    OffsetSide, PcbBoardOutline, PcbCardinalRectPad, PcbCircularBoardOutline, PcbCircularPad,
    PcbConvexBoardOutline, PcbConvexPad, PcbObroundBoardOutline, PcbObroundPad, PcbOrientedRectPad,
    PcbOrthogonalBoardOutline, PcbOrthogonalPad, PcbRectPad, PcbRoundedRectPad, PcbTrace,
    PcbViaStack, QuadraticBezier, QuinticPythagoreanHodograph, RationalQuadraticBezier,
    RectangularPocket, SpecctraGridArcWireRecord, SpecctraGridKeepoutRecord,
    SpecctraGridKeepoutShape, SpecctraGridTraceRecord, SpecctraGridViaRecord, SpecctraLayerAlias,
    SpecctraNetAlias, SweptLineSegment, TangentSpan, TraceLayer, ViaDrillIntent,
    ViaFabricationPolicy, alternating_detour_meander, arrange_cubic_beziers, arrange_explicit_arcs,
    arrange_line_segments, arrange_line_segments_with_cubic_beziers,
    arrange_line_segments_with_explicit_arcs, arrange_line_segments_with_mixed_beziers,
    arrange_line_segments_with_mixed_curves, arrange_line_segments_with_quadratic_beziers,
    arrange_line_segments_with_rational_quadratic_beziers, arrange_quadratic_beziers,
    arrange_rational_quadratic_beziers, certify_acceleration_limited_feed_time,
    certify_acceleration_limited_feed_time_for_path, certify_constant_feed_time,
    certify_constant_feed_time_for_path, certify_corner_lookahead_limits,
    certify_cubic_ph_inverse_length, certify_differential_pair_skew, certify_g1_chain,
    certify_g1_join_candidate, certify_jerk_ramp_feed_schedule, certify_length_extension,
    certify_lookahead_feed_schedule, certify_multi_phase_jerk_ramp_feed_schedule,
    certify_quintic_ph_g1_smoothing, certify_quintic_ph_inverse_length,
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
    classify_meander_candidate_slots, classify_meander_placement_slots,
    classify_meander_placement_slots_with_keepouts, classify_tangent_alignment,
    classify_tangent_chain, classify_tangent_join, g1_join_problem, import_specctra_trace_record,
    import_specctra_via_record, intersect_axis_aligned_line_cubic_bezier,
    intersect_axis_aligned_line_quadratic_bezier,
    intersect_axis_aligned_line_rational_quadratic_bezier, intersect_line_cubic_bezier,
    intersect_line_rational_quadratic_bezier, intersect_rectangular_regions,
    keepout_aware_detour_meander, length_match_problem, multi_detour_meander,
    nonuniform_detour_meander, obstacle_aware_detour_meander, offset_axis_aligned_segment,
    offset_cardinal_arc, offset_cubic_bezier_sample, offset_explicit_arc,
    offset_higher_order_bezier_sample, offset_quadratic_bezier_sample,
    oriented_tangent_alignment_problem, parse_specctra_grid_route_records,
    parse_specctra_grid_trace_records, rectangular_beads, rectangular_pocket_link_graph,
    rectangular_pocket_rings, rectangular_rest_material_graph, rectangular_serpentine_infill_graph,
    rectangular_support_footprint, serialize_specctra_grid_arc_wire_records,
    serialize_specctra_grid_keepout_records, serialize_specctra_grid_route_records,
    serialize_specctra_grid_trace_records, serialize_specctra_grid_via_records,
    single_detour_meander, specctra_grid_arc_wire_record, specctra_grid_keepout_record,
    specctra_grid_trace_record, specctra_grid_via_record, subtract_rectangular_region,
    tangent_alignment_problem,
};
use hyperreal::{Rational, Real};

fn r(value: i64) -> Real {
    Real::new(Rational::new(value))
}

fn rq(numerator: i64, denominator: i64) -> Real {
    Real::new(Rational::new(numerator) / Rational::new(denominator))
}

fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

fn pq(x_num: i64, x_den: i64, y_num: i64, y_den: i64) -> Point2 {
    Point2::new(rq(x_num, x_den), rq(y_num, y_den))
}

fn trace(net: u32, start: Point2, end: Point2) -> PcbTrace {
    strict_new!(PcbTrace;
        NetId(net),
        TraceLayer(0),
        strict_new!(SweptLineSegment; strict_segment!(start, end), r(2)).unwrap(),
    )
}

fn path_predicates(c: &mut Criterion) {
    let segment_start = p(0, 0);
    let segment_end = p(1000, 250);
    c.bench_function("line_segment_exact_construction", |b| {
        b.iter(|| {
            strict_segment!(
                black_box(segment_start.clone()),
                black_box(segment_end.clone()),
            )
        })
    });
    let tangent_segment = strict_segment!(p(0, 0), p(1000, 250));
    c.bench_function("line_segment_exact_tangent", |b| {
        b.iter(|| tangent_segment.start_tangent())
    });
    c.bench_function("tangent_alignment_exact_predicate", |b| {
        b.iter(|| classify_tangent_alignment(&p(3, 4), &p(6, 8), PredicatePolicy::STRICT))
    });
    c.bench_function("tangent_join_exact_predicate", |b| {
        b.iter(|| {
            classify_tangent_join(
                &p(10, 20),
                &p(3, 4),
                &p(10, 20),
                &p(6, 8),
                PredicatePolicy::STRICT,
            )
        })
    });
    let tangent_chain = vec![
        TangentSpan {
            start: p(0, 0),
            start_tangent: p(3, 4),
            end: p(10, 20),
            end_tangent: p(3, 4),
        },
        TangentSpan {
            start: p(10, 20),
            start_tangent: p(6, 8),
            end: p(30, 40),
            end_tangent: p(6, 8),
        },
    ];
    c.bench_function("tangent_chain_exact_predicate", |b| {
        b.iter(|| classify_tangent_chain(&tangent_chain, PredicatePolicy::STRICT))
    });
    c.bench_function("g1_chain_hypersolve_certification", |b| {
        b.iter(|| certify_g1_chain(&tangent_chain))
    });
    let line_arrangement_segments = vec![
        strict_segment!(p(0, 0), p(1000, 0)),
        strict_segment!(p(500, -250), p(500, 250)),
        strict_segment!(p(250, 0), p(750, 0)),
        strict_segment!(p(1000, 0), p(1200, 200)),
    ];
    c.bench_function("line_arrangement_exact_cleanup", |b| {
        b.iter(|| arrange_line_segments(&line_arrangement_segments, PredicatePolicy::STRICT))
    });
    let line_cell_square = vec![
        strict_segment!(p(0, 0), p(1000, 0)),
        strict_segment!(p(1000, 0), p(1000, 1000)),
        strict_segment!(p(1000, 1000), p(0, 1000)),
        strict_segment!(p(0, 1000), p(0, 0)),
        strict_segment!(p(0, 0), p(1000, 1000)),
    ];
    c.bench_function("line_arrangement_exact_cell_graph", |b| {
        b.iter(|| arrange_line_segments(&line_cell_square, PredicatePolicy::STRICT))
    });
    let line_arc_lines = vec![
        strict_segment!(p(-600, 0), p(600, 0)),
        strict_segment!(p(0, -600), p(0, 600)),
        strict_segment!(p(-500, 500), p(500, 500)),
    ];
    let line_arc_arcs = vec![
        strict_new!(ExplicitCircularArc; p(0, 0), r(500), p(500, 0), p(500, 0), ArcDirection::Ccw)
            .unwrap(),
    ];
    c.bench_function("line_arc_arrangement_axis_cleanup", |b| {
        b.iter(|| {
            arrange_line_segments_with_explicit_arcs(
                &line_arc_lines,
                &line_arc_arcs,
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_arc_general_lines = vec![strict_segment!(p(-600, -800), p(600, 800))];
    c.bench_function("line_arc_arrangement_general_line_cleanup", |b| {
        b.iter(|| {
            arrange_line_segments_with_explicit_arcs(
                &line_arc_general_lines,
                &line_arc_arcs,
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_arc_cell_lines = vec![strict_segment!(p(-500, 0), p(500, 0))];
    let line_arc_cell_arcs = vec![
        strict_new!(ExplicitCircularArc; p(0, 0), r(500), p(500, 0), p(-500, 0), ArcDirection::Ccw)
            .unwrap(),
    ];
    c.bench_function("line_arc_arrangement_exact_cell_graph", |b| {
        b.iter(|| {
            arrange_line_segments_with_explicit_arcs(
                &line_arc_cell_lines,
                &line_arc_cell_arcs,
                PredicatePolicy::STRICT,
            )
        })
    });
    let arc_arrangement_arcs = vec![
        strict_new!(ExplicitCircularArc;
            p(-300, 0),
            r(500),
            p(-300, -500),
            p(-300, 500),
            ArcDirection::Ccw,
        )
        .unwrap(),
        strict_new!(ExplicitCircularArc;
            p(300, 0),
            r(500),
            p(300, 500),
            p(300, -500),
            ArcDirection::Ccw,
        )
        .unwrap(),
        strict_new!(ExplicitCircularArc; p(0, 0), r(500), p(500, 0), p(-500, 0), ArcDirection::Ccw)
            .unwrap(),
    ];
    c.bench_function("explicit_arc_arrangement_split_cleanup", |b| {
        b.iter(|| arrange_explicit_arcs(&arc_arrangement_arcs, PredicatePolicy::STRICT))
    });
    let arc_cell_arcs = vec![
        strict_new!(ExplicitCircularArc; p(0, 0), r(500), p(500, 0), p(-500, 0), ArcDirection::Ccw)
            .unwrap(),
        strict_new!(ExplicitCircularArc; p(0, 0), r(500), p(-500, 0), p(500, 0), ArcDirection::Ccw)
            .unwrap(),
    ];
    c.bench_function("explicit_arc_arrangement_exact_cell_graph", |b| {
        b.iter(|| arrange_explicit_arcs(&arc_cell_arcs, PredicatePolicy::STRICT))
    });
    let tangent_span_arc =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    let tangent_span_curve = CubicBezier::new(p(-3, 4), p(-7, 1), p(-9, 1), p(-13, 4));
    let tangent_span_conic =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(2)).unwrap();
    c.bench_function("tangent_span_from_exact_primitives", |b| {
        b.iter(|| {
            (
                TangentSpan::from_line_segment(&tangent_segment),
                TangentSpan::from_explicit_arc(&tangent_span_arc),
                TangentSpan::from_cubic_bezier(&tangent_span_curve),
                TangentSpan::from_rational_quadratic_bezier(&tangent_span_conic),
            )
        })
    });
    let tangent_candidate = p(3, 4);
    let tangent_target = p(6, 8);
    c.bench_function("tangent_alignment_problem_construction", |b| {
        b.iter(|| {
            tangent_alignment_problem(
                black_box(tangent_candidate.clone()),
                black_box(tangent_target.clone()),
            )
        })
    });
    let tangent_model =
        tangent_alignment_problem(tangent_candidate.clone(), tangent_target.clone());
    c.bench_function("tangent_alignment_hypersolve_certification", |b| {
        b.iter(|| certify_tangent_alignment_candidate(&tangent_model))
    });
    let oriented_tangent_model = oriented_tangent_alignment_problem(p(3, 4), p(6, 8));
    c.bench_function("oriented_tangent_alignment_hypersolve_certification", |b| {
        b.iter(|| certify_tangent_alignment_candidate(&oriented_tangent_model))
    });
    let g1_join_model = g1_join_problem(p(10, 20), p(3, 4), p(10, 20), p(6, 8));
    c.bench_function("g1_join_hypersolve_certification", |b| {
        b.iter(|| certify_g1_join_candidate(&g1_join_model))
    });

    let bezier = QuadraticBezier::new(p(0, 0), p(500, 200), p(1000, 0));
    let half = BezierParameter::new(1, 2).unwrap();
    c.bench_function("quadratic_bezier_exact_eval", |b| {
        b.iter(|| bezier.eval(half))
    });
    c.bench_function("quadratic_bezier_exact_hodograph", |b| {
        b.iter(|| bezier.derivative(half))
    });
    c.bench_function("quadratic_bezier_exact_speed_squared", |b| {
        b.iter(|| bezier.speed_squared(half))
    });
    let line_quadratic_line = strict_segment!(p(0, 0), p(1000, 0));
    c.bench_function("line_quadratic_bezier_exact_events", |b| {
        b.iter(|| {
            intersect_axis_aligned_line_quadratic_bezier(
                &line_quadratic_line,
                &bezier,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_quadratic_bezier_arrangement_cleanup", |b| {
        b.iter(|| {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_line),
                std::slice::from_ref(&bezier),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_quadratic_cell_line = strict_segment!(p(0, 0), p(1000, 0));
    let line_quadratic_cell_curve = QuadraticBezier::new(p(0, 0), p(500, 1000), p(1000, 0));
    c.bench_function("line_quadratic_bezier_exact_cell_graph", |b| {
        b.iter(|| {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_cell_line),
                std::slice::from_ref(&line_quadratic_cell_curve),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_quadratic_diagonal_line = strict_segment!(p(0, 100), p(400, 300));
    let line_quadratic_diagonal_curve = QuadraticBezier::new(p(0, 0), p(200, 400), p(400, 0));
    c.bench_function("line_quadratic_bezier_general_line_exact_cell_graph", |b| {
        b.iter(|| {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_diagonal_line),
                std::slice::from_ref(&line_quadratic_diagonal_curve),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_quadratic_overlap_line = strict_segment!(p(250, 0), p(750, 0));
    let line_quadratic_overlap_curve = QuadraticBezier::new(p(0, 0), p(500, 0), p(1000, 0));
    c.bench_function("line_quadratic_bezier_overlap_promotion", |b| {
        b.iter(|| {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_overlap_line),
                std::slice::from_ref(&line_quadratic_overlap_curve),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_quadratic_nonlinear_overlap_line = strict_segment!(p(250, 0), p(750, 0));
    let line_quadratic_nonlinear_overlap_curve =
        QuadraticBezier::new(p(0, 0), p(300, 0), p(1000, 0));
    c.bench_function("line_quadratic_bezier_nonlinear_overlap_promotion", |b| {
        b.iter(|| {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_nonlinear_overlap_line),
                std::slice::from_ref(&line_quadratic_nonlinear_overlap_curve),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_quadratic_general_nonlinear_overlap_line =
        strict_segment!(pq(9, 16, 9, 16), pq(33, 16, 33, 16));
    let line_quadratic_general_nonlinear_overlap_curve =
        QuadraticBezier::new(p(0, 0), p(1, 1), p(3, 3));
    c.bench_function(
        "line_quadratic_bezier_general_nonlinear_overlap_promotion",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_quadratic_beziers(
                    std::slice::from_ref(&line_quadratic_general_nonlinear_overlap_line),
                    std::slice::from_ref(&line_quadratic_general_nonlinear_overlap_curve),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    let bezier_events = vec![vec![
        BezierParameter::new(1, 4).unwrap(),
        BezierParameter::new(1, 2).unwrap(),
        BezierParameter::new(3, 4).unwrap(),
    ]];
    c.bench_function("quadratic_bezier_arrangement_split_cleanup", |b| {
        b.iter(|| {
            arrange_quadratic_beziers(
                std::slice::from_ref(&bezier),
                &bezier_events,
                PredicatePolicy::STRICT,
            )
        })
    });
    let quadratic_loop_upper = QuadraticBezier::new(p(0, 0), p(500, 1000), p(1000, 0));
    let quadratic_loop_lower = QuadraticBezier::new(p(1000, 0), p(500, -1000), p(0, 0));
    c.bench_function("quadratic_bezier_arrangement_exact_cell_graph", |b| {
        b.iter(|| {
            arrange_quadratic_beziers(
                &[quadratic_loop_upper.clone(), quadratic_loop_lower.clone()],
                &[vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| (report.cell_graph.faces, report.cell_graph.loop_roles))
        })
    });
    let true_cubic_loop_outer_upper =
        CubicBezier::new(p(0, 0), p(0, 750), p(1000, 250), p(1000, 0));
    let true_cubic_loop_outer_lower =
        CubicBezier::new(p(1000, 0), p(1000, -750), p(0, -250), p(0, 0));
    let true_cubic_loop_inner_upper =
        CubicBezier::new(p(250, 0), p(250, 250), p(750, 125), p(750, 0));
    let true_cubic_loop_inner_lower =
        CubicBezier::new(p(750, 0), p(750, -250), p(250, -125), p(250, 0));
    c.bench_function("cubic_bezier_algebraic_loop_role_replay", |b| {
        b.iter(|| {
            arrange_cubic_beziers(
                &[
                    true_cubic_loop_outer_upper.clone(),
                    true_cubic_loop_outer_lower.clone(),
                    true_cubic_loop_inner_upper.clone(),
                    true_cubic_loop_inner_lower.clone(),
                ],
                &[vec![], vec![], vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.loop_roles)
        })
    });
    let duplicate_cubic_forward = CubicBezier::new(p(0, 0), p(250, 1000), p(750, 1000), p(1000, 0));
    let duplicate_cubic_reverse = CubicBezier::new(p(1000, 0), p(750, 1000), p(250, 1000), p(0, 0));
    c.bench_function("cubic_bezier_duplicate_span_cell_graph", |b| {
        b.iter(|| {
            arrange_cubic_beziers(
                &[
                    duplicate_cubic_forward.clone(),
                    duplicate_cubic_reverse.clone(),
                ],
                &[vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.edges)
        })
    });
    let tangent_quadratic_left_upper = QuadraticBezier::new(p(-100, 0), p(0, 100), p(100, 0));
    let tangent_quadratic_left_lower = QuadraticBezier::new(p(100, 0), p(0, -100), p(-100, 0));
    let tangent_quadratic_right_upper = QuadraticBezier::new(p(300, 100), p(400, 300), p(500, 100));
    let tangent_quadratic_right_lower =
        QuadraticBezier::new(p(500, 100), p(400, -100), p(300, 100));
    c.bench_function("quadratic_bezier_tangent_ray_loop_roles", |b| {
        b.iter(|| {
            arrange_quadratic_beziers(
                &[
                    tangent_quadratic_left_upper.clone(),
                    tangent_quadratic_left_lower.clone(),
                    tangent_quadratic_right_upper.clone(),
                    tangent_quadratic_right_lower.clone(),
                ],
                &[vec![], vec![], vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.loop_roles)
        })
    });
    let triple_root_cubic_left_upper = CubicBezier::new(p(-1, 0), p(-1, 1), p(1, 1), p(1, 0));
    let triple_root_cubic_left_lower = CubicBezier::new(p(1, 0), p(1, -1), p(-1, -1), p(-1, 0));
    let triple_root_cubic_crossing = CubicBezier::new(
        pq(3, 1, -5, 8),
        pq(11, 3, 11, 8),
        pq(13, 3, -5, 8),
        pq(5, 1, 11, 8),
    );
    let triple_root_cubic_return = CubicBezier::new(
        pq(5, 1, 11, 8),
        pq(7, 1, 17, 24),
        pq(7, 1, 1, 24),
        pq(3, 1, -5, 8),
    );
    c.bench_function("cubic_bezier_triple_root_ray_loop_roles", |b| {
        b.iter(|| {
            arrange_cubic_beziers(
                &[
                    triple_root_cubic_left_upper.clone(),
                    triple_root_cubic_left_lower.clone(),
                    triple_root_cubic_crossing.clone(),
                    triple_root_cubic_return.clone(),
                ],
                &[vec![], vec![], vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.loop_roles)
        })
    });
    let conic =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 200), p(1000, 0), r(2)).unwrap();
    c.bench_function("rational_quadratic_bezier_exact_eval", |b| {
        b.iter(|| conic.eval(half))
    });
    c.bench_function("rational_quadratic_bezier_exact_hodograph", |b| {
        b.iter(|| conic.derivative(half))
    });
    c.bench_function("rational_quadratic_bezier_exact_speed_squared", |b| {
        b.iter(|| conic.speed_squared(half))
    });
    c.bench_function("rational_quadratic_bezier_arrangement_split_cleanup", |b| {
        b.iter(|| {
            arrange_rational_quadratic_beziers(
                std::slice::from_ref(&conic),
                &bezier_events,
                PredicatePolicy::STRICT,
            )
        })
    });
    let conic_loop_upper =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), r(2)).unwrap();
    let conic_loop_lower =
        strict_new!(RationalQuadraticBezier; p(1000, 0), p(500, -1000), p(0, 0), r(2)).unwrap();
    let nested_conic_loop_upper =
        strict_new!(RationalQuadraticBezier; p(250, 0), p(500, 375), p(750, 0), r(2)).unwrap();
    let nested_conic_loop_lower =
        strict_new!(RationalQuadraticBezier; p(750, 0), p(500, -375), p(250, 0), r(2)).unwrap();
    c.bench_function("rational_quadratic_bezier_loop_role_replay", |b| {
        b.iter(|| {
            arrange_rational_quadratic_beziers(
                &[
                    conic_loop_upper.clone(),
                    conic_loop_lower.clone(),
                    nested_conic_loop_upper.clone(),
                    nested_conic_loop_lower.clone(),
                ],
                &[vec![], vec![], vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.loop_roles)
        })
    });
    let line_conic =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), r(1)).unwrap();
    let line_conic_line = strict_segment!(p(0, 375), p(1000, 375));
    c.bench_function("line_rational_quadratic_bezier_exact_events", |b| {
        b.iter(|| {
            intersect_axis_aligned_line_rational_quadratic_bezier(
                &line_conic_line,
                &line_conic,
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_conic_diagonal =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), r(1)).unwrap();
    let line_conic_diagonal_line = strict_segment!(p(0, 250), p(1000, 750));
    c.bench_function(
        "line_rational_quadratic_bezier_general_line_exact_events",
        |b| {
            b.iter(|| {
                intersect_line_rational_quadratic_bezier(
                    &line_conic_diagonal_line,
                    &line_conic_diagonal,
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    let line_conic_general_overlap =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 500), p(1000, 1000), r(1)).unwrap();
    let line_conic_general_overlap_line = strict_segment!(p(250, 250), p(750, 750));
    c.bench_function(
        "line_rational_quadratic_bezier_general_overlap_promotion",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_rational_quadratic_beziers(
                    std::slice::from_ref(&line_conic_general_overlap_line),
                    std::slice::from_ref(&line_conic_general_overlap),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    c.bench_function("line_rational_quadratic_bezier_arrangement_cleanup", |b| {
        b.iter(|| {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_line),
                std::slice::from_ref(&line_conic),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_rational_quadratic_bezier_exact_cell_graph", |b| {
        b.iter(|| {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_line),
                std::slice::from_ref(&line_conic),
                PredicatePolicy::STRICT,
            )
            .map(|report| (report.cell_graph.faces, report.cell_graph.loop_roles))
        })
    });
    let line_conic_atan_area =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), rq(1, 2)).unwrap();
    let line_conic_atan_chord = strict_segment!(p(0, 0), p(1000, 0));
    c.bench_function("line_rational_quadratic_bezier_atan_cell_area", |b| {
        b.iter(|| {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_atan_chord),
                std::slice::from_ref(&line_conic_atan_area),
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.faces)
        })
    });
    let line_conic_log_area =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), r(2)).unwrap();
    c.bench_function("line_rational_quadratic_bezier_log_cell_area", |b| {
        b.iter(|| {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_atan_chord),
                std::slice::from_ref(&line_conic_log_area),
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.faces)
        })
    });
    let line_conic_overlap =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 0), p(1000, 0), r(2)).unwrap();
    let line_conic_overlap_line = strict_segment!(pq(3500, 11, 0, 1), pq(7500, 11, 0, 1));
    c.bench_function("line_rational_quadratic_bezier_overlap_promotion", |b| {
        b.iter(|| {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_overlap_line),
                std::slice::from_ref(&line_conic_overlap),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_conic_nonmonotone_overlap =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(1000, 0), p(0, 0), r(1)).unwrap();
    let line_conic_nonmonotone_line = strict_segment!(p(125, 0), p(375, 0));
    c.bench_function(
        "line_rational_quadratic_bezier_algebraic_order_evidence",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_rational_quadratic_beziers(
                    std::slice::from_ref(&line_conic_nonmonotone_line),
                    std::slice::from_ref(&line_conic_nonmonotone_overlap),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    c.bench_function(
        "line_rational_quadratic_bezier_algebraic_sequence_readiness",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_rational_quadratic_beziers(
                    std::slice::from_ref(&line_conic_nonmonotone_line),
                    std::slice::from_ref(&line_conic_nonmonotone_overlap),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    c.bench_function(
        "line_rational_quadratic_bezier_algebraic_source_spans",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_rational_quadratic_beziers(
                    std::slice::from_ref(&line_conic_nonmonotone_line),
                    std::slice::from_ref(&line_conic_nonmonotone_overlap),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    c.bench_function(
        "line_rational_quadratic_bezier_algebraic_endpoint_envelopes",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_rational_quadratic_beziers(
                    std::slice::from_ref(&line_conic_nonmonotone_line),
                    std::slice::from_ref(&line_conic_nonmonotone_overlap),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    c.bench_function(
        "line_rational_quadratic_bezier_algebraic_envelope_extrema_replay",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_rational_quadratic_beziers(
                    std::slice::from_ref(&line_conic_nonmonotone_line),
                    std::slice::from_ref(&line_conic_nonmonotone_overlap),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    let line_conic_exact_root_overlap =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(8, 0), p(0, 0), r(1)).unwrap();
    let line_conic_exact_root_line = strict_segment!(p(0, 0), p(3, 0));
    c.bench_function(
        "line_rational_quadratic_bezier_exact_algebraic_promotion",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_rational_quadratic_beziers(
                    std::slice::from_ref(&line_conic_exact_root_line),
                    std::slice::from_ref(&line_conic_exact_root_overlap),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    let cubic = CubicBezier::new(p(0, 0), p(300, 300), p(700, 300), p(1000, 0));
    c.bench_function("cubic_bezier_exact_eval", |b| b.iter(|| cubic.eval(half)));
    c.bench_function("cubic_bezier_exact_hodograph", |b| {
        b.iter(|| cubic.derivative(half))
    });
    c.bench_function("cubic_bezier_exact_speed_squared", |b| {
        b.iter(|| cubic.speed_squared(half))
    });
    c.bench_function("cubic_bezier_arrangement_split_cleanup", |b| {
        b.iter(|| {
            arrange_cubic_beziers(
                std::slice::from_ref(&cubic),
                &bezier_events,
                PredicatePolicy::STRICT,
            )
        })
    });
    let cubic_loop_upper = CubicBezier::new(p(0, 0), p(0, 500), p(1000, 500), p(1000, 0));
    let cubic_loop_lower = CubicBezier::new(p(1000, 0), p(1000, -500), p(0, -500), p(0, 0));
    c.bench_function("cubic_bezier_arrangement_exact_cell_graph", |b| {
        b.iter(|| {
            arrange_cubic_beziers(
                &[cubic_loop_upper.clone(), cubic_loop_lower.clone()],
                &[vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph)
        })
    });
    let mixed_family_line = strict_segment!(p(0, 0), p(2000, 0));
    let mixed_family_quadratic = QuadraticBezier::new(p(0, 0), p(200, 400), p(400, 0));
    let mixed_family_cubic = CubicBezier::new(p(800, 0), p(800, 300), p(1200, 300), p(1200, 0));
    let mixed_family_conic =
        strict_new!(RationalQuadraticBezier; p(1600, 0), p(1800, 400), p(2000, 0), r(2)).unwrap();
    c.bench_function("line_mixed_bezier_arrangement_exact_cell_graph", |b| {
        b.iter(|| {
            arrange_line_segments_with_mixed_beziers(
                std::slice::from_ref(&mixed_family_line),
                std::slice::from_ref(&mixed_family_quadratic),
                std::slice::from_ref(&mixed_family_cubic),
                std::slice::from_ref(&mixed_family_conic),
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph)
        })
    });
    let mixed_curve_line = strict_segment!(p(0, 0), p(2800, 0));
    let mixed_curve_arc =
        strict_new!(ExplicitCircularArc; p(200, 0), r(200), p(0, 0), p(400, 0), ArcDirection::Cw)
            .unwrap();
    let mixed_curve_quadratic = QuadraticBezier::new(p(800, 0), p(1000, 400), p(1200, 0));
    let mixed_curve_cubic = CubicBezier::new(p(1600, 0), p(1600, 300), p(2000, 300), p(2000, 0));
    let mixed_curve_conic =
        strict_new!(RationalQuadraticBezier; p(2400, 0), p(2600, 400), p(2800, 0), r(2)).unwrap();
    c.bench_function("line_mixed_curve_arrangement_exact_cell_graph", |b| {
        b.iter(|| {
            arrange_line_segments_with_mixed_curves(
                std::slice::from_ref(&mixed_curve_line),
                std::slice::from_ref(&mixed_curve_arc),
                std::slice::from_ref(&mixed_curve_quadratic),
                std::slice::from_ref(&mixed_curve_cubic),
                std::slice::from_ref(&mixed_curve_conic),
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph)
        })
    });
    let sweep_box_line = strict_segment!(p(0, 0), p(800, 0));
    let sweep_box_arc =
        strict_new!(ExplicitCircularArc; p(400, 0), r(400), p(0, 0), p(800, 0), ArcDirection::Cw)
            .unwrap();
    let sweep_box_quadratic = QuadraticBezier::new(p(200, -100), p(400, -300), p(600, -100));
    c.bench_function("line_mixed_curve_sweep_box_admission", |b| {
        b.iter(|| {
            arrange_line_segments_with_mixed_curves(
                std::slice::from_ref(&sweep_box_line),
                std::slice::from_ref(&sweep_box_arc),
                std::slice::from_ref(&sweep_box_quadratic),
                &[],
                &[],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph)
        })
    });
    let bezier_extrema_box_line = strict_segment!(p(0, 0), p(400, 0));
    let bezier_extrema_box_quadratic = QuadraticBezier::new(p(0, 0), p(200, 200), p(400, 0));
    let bezier_extrema_box_cubic = CubicBezier::new(
        p(0, 200),
        pq(100, 1, 300, 2),
        pq(300, 1, 300, 2),
        p(400, 200),
    );
    c.bench_function("line_mixed_bezier_extrema_box_admission", |b| {
        b.iter(|| {
            arrange_line_segments_with_mixed_beziers(
                std::slice::from_ref(&bezier_extrema_box_line),
                std::slice::from_ref(&bezier_extrema_box_quadratic),
                std::slice::from_ref(&bezier_extrema_box_cubic),
                &[],
                PredicatePolicy::STRICT,
            )
            .map(|report| (report.fragment_envelopes, report.fragment_separations))
        })
    });
    let conic_extrema_box_conic =
        strict_new!(RationalQuadraticBezier; p(0, 200), p(200, 0), p(400, 200), rq(1, 3)).unwrap();
    c.bench_function("line_mixed_conic_extrema_box_admission", |b| {
        b.iter(|| {
            arrange_line_segments_with_mixed_beziers(
                std::slice::from_ref(&bezier_extrema_box_line),
                std::slice::from_ref(&bezier_extrema_box_quadratic),
                &[],
                std::slice::from_ref(&conic_extrema_box_conic),
                PredicatePolicy::STRICT,
            )
            .map(|report| (report.fragment_envelopes, report.fragment_separations))
        })
    });
    let mixed_evidence_line = strict_segment!(p(200, 0), p(600, 0));
    let mixed_evidence_cubic = CubicBezier::new(p(0, 0), p(100, 0), p(700, 0), p(800, 0));
    let mixed_evidence_conic =
        strict_new!(RationalQuadraticBezier; p(1000, 0), p(1800, 0), p(1000, 0), r(1)).unwrap();
    let mixed_evidence_conic_line = strict_segment!(p(1100, 0), p(1300, 0));
    c.bench_function("line_mixed_bezier_algebraic_evidence_retention", |b| {
        b.iter(|| {
            arrange_line_segments_with_mixed_beziers(
                &[
                    mixed_evidence_line.clone(),
                    mixed_evidence_conic_line.clone(),
                ],
                &[],
                std::slice::from_ref(&mixed_evidence_cubic),
                std::slice::from_ref(&mixed_evidence_conic),
                PredicatePolicy::STRICT,
            )
            .map(|report| {
                (
                    report
                        .cubic_algebraic_evidence
                        .algebraic_overlap_breakpoints,
                    report
                        .rational_quadratic_algebraic_evidence
                        .algebraic_breakpoints,
                    report.fragment_separations,
                )
            })
        })
    });
    let mixed_endpoint_contact_line = strict_segment!(p(0, 0), p(800, 0));
    let mixed_endpoint_contact_quadratic = QuadraticBezier::new(p(0, 0), p(200, 200), p(400, 0));
    let mixed_endpoint_contact_cubic =
        CubicBezier::new(p(400, 0), p(500, -100), p(700, -100), p(800, 0));
    c.bench_function("line_mixed_bezier_endpoint_contact_certificate", |b| {
        b.iter(|| {
            arrange_line_segments_with_mixed_beziers(
                std::slice::from_ref(&mixed_endpoint_contact_line),
                std::slice::from_ref(&mixed_endpoint_contact_quadratic),
                std::slice::from_ref(&mixed_endpoint_contact_cubic),
                &[],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.fragment_separations)
        })
    });
    let line_cubic = CubicBezier::new(
        p(0, 0),
        pq(1000, 3, 500, 1),
        pq(2000, 3, 500, 1),
        p(1000, 0),
    );
    let line_cubic_line = strict_segment!(pq(0, 1, 375, 1), pq(1000, 1, 375, 1));
    c.bench_function("line_cubic_bezier_exact_events", |b| {
        b.iter(|| {
            intersect_axis_aligned_line_cubic_bezier(
                &line_cubic_line,
                &line_cubic,
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_cubic_diagonal_line = strict_segment!(p(0, 100), p(400, 300));
    c.bench_function("line_cubic_bezier_general_line_exact_events", |b| {
        b.iter(|| {
            intersect_line_cubic_bezier(
                &line_cubic_diagonal_line,
                &line_cubic,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_cubic_bezier_arrangement_cleanup", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_line),
                std::slice::from_ref(&line_cubic),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_cubic_cell = CubicBezier::new(p(0, 0), p(0, 500), p(1000, 500), p(1000, 0));
    let line_cubic_cell_line = strict_segment!(p(0, 0), p(1000, 0));
    c.bench_function("line_cubic_bezier_exact_cell_graph", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_cell_line),
                std::slice::from_ref(&line_cubic_cell),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_cubic_overlap =
        CubicBezier::new(p(0, 0), pq(1000, 3, 0, 1), pq(2000, 3, 0, 1), p(1000, 0));
    let line_cubic_overlap_line = strict_segment!(p(250, 0), p(750, 0));
    c.bench_function("line_cubic_bezier_overlap_promotion", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_overlap_line),
                std::slice::from_ref(&line_cubic_overlap),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_cubic_general_overlap =
        CubicBezier::new(p(0, 0), pq(8, 3, 8, 3), pq(16, 3, 16, 3), p(8, 8));
    let line_cubic_general_overlap_line = strict_segment!(p(2, 2), p(6, 6));
    c.bench_function("line_cubic_bezier_general_overlap_promotion", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_general_overlap_line),
                std::slice::from_ref(&line_cubic_general_overlap),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_cubic_exact_overlap = CubicBezier::new(p(0, 0), p(8, 0), p(8, 0), p(0, 0));
    let line_cubic_exact_overlap_line = strict_segment!(p(0, 0), pq(9, 2, 0, 1));
    c.bench_function("line_cubic_bezier_exact_algebraic_overlap_promotion", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_exact_overlap_line),
                std::slice::from_ref(&line_cubic_exact_overlap),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function(
        "line_cubic_bezier_exact_algebraic_overlap_extrema_envelopes",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_cubic_beziers(
                    std::slice::from_ref(&line_cubic_exact_overlap_line),
                    std::slice::from_ref(&line_cubic_exact_overlap),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    let line_cubic_nonlinear_overlap = CubicBezier::new(p(0, 0), p(100, 0), p(700, 0), p(800, 0));
    let line_cubic_nonlinear_overlap_line = strict_segment!(p(200, 0), p(600, 0));
    c.bench_function("line_cubic_bezier_nonlinear_overlap_evidence", |b| {
        b.iter(|| {
            intersect_axis_aligned_line_cubic_bezier(
                &line_cubic_nonlinear_overlap_line,
                &line_cubic_nonlinear_overlap,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_cubic_bezier_nonlinear_overlap_retention", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_nonlinear_overlap_line),
                std::slice::from_ref(&line_cubic_nonlinear_overlap),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_cubic_bezier_nonlinear_overlap_ordering", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_nonlinear_overlap_line),
                std::slice::from_ref(&line_cubic_nonlinear_overlap),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_cubic_bezier_nonlinear_overlap_envelopes", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_nonlinear_overlap_line),
                std::slice::from_ref(&line_cubic_nonlinear_overlap),
                PredicatePolicy::STRICT,
            )
        })
    });
    let line_cubic_algebraic = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line_cubic_algebraic_line = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));
    let line_cubic_general_algebraic_line = strict_segment!(pq(0, 1, -3, 8), pq(1, 1, 5, 8));
    c.bench_function("line_cubic_bezier_algebraic_support_point_images", |b| {
        b.iter(|| {
            intersect_axis_aligned_line_cubic_bezier(
                &line_cubic_algebraic_line,
                &line_cubic_algebraic,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function(
        "line_cubic_bezier_general_algebraic_support_point_images",
        |b| {
            b.iter(|| {
                intersect_line_cubic_bezier(
                    &line_cubic_general_algebraic_line,
                    &line_cubic_algebraic,
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    c.bench_function("line_cubic_bezier_algebraic_breakpoint_retention", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_algebraic_line),
                std::slice::from_ref(&line_cubic_algebraic),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function(
        "line_cubic_bezier_exact_algebraic_breakpoint_promotion",
        |b| {
            b.iter(|| {
                arrange_line_segments_with_cubic_beziers(
                    std::slice::from_ref(&line_cubic_algebraic_line),
                    std::slice::from_ref(&line_cubic_algebraic),
                    PredicatePolicy::STRICT,
                )
            })
        },
    );
    let line_cubic_three_root = CubicBezier::new(
        pq(0, 1, -2, 25),
        pq(1, 3, 7, 50),
        pq(2, 3, -7, 50),
        pq(1, 1, 2, 25),
    );
    let line_cubic_three_root_line = strict_segment!(p(0, 0), p(1, 0));
    c.bench_function("line_cubic_bezier_algebraic_order_evidence", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_three_root_line),
                std::slice::from_ref(&line_cubic_three_root),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_cubic_bezier_algebraic_sequence_readiness", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_three_root_line),
                std::slice::from_ref(&line_cubic_three_root),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_cubic_bezier_algebraic_source_spans", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_three_root_line),
                std::slice::from_ref(&line_cubic_three_root),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_cubic_bezier_algebraic_endpoint_envelopes", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_three_root_line),
                std::slice::from_ref(&line_cubic_three_root),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("line_cubic_bezier_algebraic_envelope_extrema_replay", |b| {
        b.iter(|| {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_three_root_line),
                std::slice::from_ref(&line_cubic_three_root),
                PredicatePolicy::STRICT,
            )
        })
    });
    let quintic = HigherOrderBezier::quintic(
        p(0, 0),
        p(200, 100),
        p(400, 200),
        p(600, 200),
        p(800, 100),
        p(1000, 0),
    );
    c.bench_function("higher_order_bezier_exact_eval", |b| {
        b.iter(|| quintic.eval(half))
    });
    c.bench_function("higher_order_bezier_exact_hodograph", |b| {
        b.iter(|| quintic.derivative(half))
    });
    c.bench_function("higher_order_bezier_exact_speed_squared", |b| {
        b.iter(|| quintic.speed_squared(half))
    });
    let ph = strict_new!(CubicPythagoreanHodograph; p(0, 0), r(1), r(0), r(0), r(1)).unwrap();
    c.bench_function("cubic_ph_exact_length", |b| b.iter(|| ph.exact_length()));
    c.bench_function("cubic_ph_inverse_length_certification", |b| {
        b.iter(|| certify_cubic_ph_inverse_length(&ph, rq(1, 3), half, PredicatePolicy::STRICT))
    });
    let quintic_ph =
        strict_new!(QuinticPythagoreanHodograph; p(0, 0), r(1), r(1), r(0), r(0), r(0), r(0))
            .unwrap();
    c.bench_function("quintic_ph_exact_length", |b| {
        b.iter(|| quintic_ph.exact_length())
    });
    c.bench_function("quintic_ph_inverse_length_certification", |b| {
        b.iter(|| {
            certify_quintic_ph_inverse_length(
                &quintic_ph,
                rq(19, 24),
                half,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("quintic_ph_g1_smoothing_certification", |b| {
        b.iter(|| {
            certify_quintic_ph_g1_smoothing(
                &quintic_ph,
                p(0, 0),
                p(1, 0),
                p(7, 3),
                p(4, 0),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("quadratic_bezier_offset_sample", |b| {
        b.iter(|| {
            offset_quadratic_bezier_sample(
                &bezier,
                half,
                r(25),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("cubic_bezier_offset_sample", |b| {
        b.iter(|| {
            offset_cubic_bezier_sample(
                &cubic,
                half,
                r(25),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("higher_order_bezier_offset_sample", |b| {
        b.iter(|| {
            offset_higher_order_bezier_sample(
                &quintic,
                half,
                r(25),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("explicit_circular_arc_exact_construction", |b| {
        b.iter(|| strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw))
    });
    let explicit_arc =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    c.bench_function("explicit_circular_arc_sweep_class_fact", |b| {
        b.iter(|| explicit_arc.facts().sweep_class)
    });
    c.bench_function("explicit_circular_arc_point_membership", |b| {
        b.iter(|| explicit_arc.classify_point(&p(0, 5), PredicatePolicy::STRICT))
    });
    let explicit_arc_line = strict_segment!(p(-10, 4), p(10, 4));
    c.bench_function("explicit_circular_arc_axis_line_intersection", |b| {
        b.iter(|| {
            explicit_arc.intersect_axis_aligned_segment(&explicit_arc_line, PredicatePolicy::STRICT)
        })
    });
    let explicit_arc_general_line = strict_segment!(p(-6, -8), p(6, 8));
    c.bench_function("explicit_circular_arc_general_line_intersection", |b| {
        b.iter(|| {
            explicit_arc.intersect_segment(&explicit_arc_general_line, PredicatePolicy::STRICT)
        })
    });
    let explicit_arc_subset =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(0, 5), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    c.bench_function("explicit_circular_arc_same_circle_overlap", |b| {
        b.iter(|| {
            explicit_arc.classify_same_circle_overlap(&explicit_arc_subset, PredicatePolicy::STRICT)
        })
    });
    let external_tangent_arc =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(15, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    c.bench_function("explicit_circular_arc_circle_relation", |b| {
        b.iter(|| {
            explicit_arc.classify_circle_relation(&external_tangent_arc, PredicatePolicy::STRICT)
        })
    });
    let tangent_membership_arc =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(0, 5), ArcDirection::Ccw)
            .unwrap();
    let tangent_membership_other =
        strict_new!(ExplicitCircularArc; p(10, 0), r(5), p(5, 0), p(10, 5), ArcDirection::Ccw)
            .unwrap();
    c.bench_function("explicit_circular_arc_tangent_intersection", |b| {
        b.iter(|| {
            tangent_membership_arc
                .classify_tangent_intersection(&tangent_membership_other, PredicatePolicy::STRICT)
        })
    });
    let secant_intersection_arc =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(5, 0), p(5, 0), ArcDirection::Ccw)
            .unwrap();
    let secant_intersection_other =
        strict_new!(ExplicitCircularArc; p(6, 0), r(5), p(11, 0), p(11, 0), ArcDirection::Ccw)
            .unwrap();
    c.bench_function("explicit_circular_arc_secant_intersection", |b| {
        b.iter(|| {
            secant_intersection_arc
                .intersect_arc(&secant_intersection_other, PredicatePolicy::STRICT)
        })
    });
    c.bench_function("explicit_circular_arc_arrangement_dispatch", |b| {
        b.iter(|| {
            secant_intersection_arc
                .arrange_with(&secant_intersection_other, PredicatePolicy::STRICT)
        })
    });
    let arc_loop_outer_upper =
        strict_new!(ExplicitCircularArc; p(400, 0), r(400), p(0, 0), p(800, 0), ArcDirection::Cw)
            .unwrap();
    let arc_loop_outer_lower =
        strict_new!(ExplicitCircularArc; p(400, 0), r(400), p(800, 0), p(0, 0), ArcDirection::Cw)
            .unwrap();
    let arc_loop_inner_upper =
        strict_new!(ExplicitCircularArc; p(400, 0), r(200), p(200, 0), p(600, 0), ArcDirection::Cw)
            .unwrap();
    let arc_loop_inner_lower =
        strict_new!(ExplicitCircularArc; p(400, 0), r(200), p(600, 0), p(200, 0), ArcDirection::Cw)
            .unwrap();
    c.bench_function("explicit_circular_arc_loop_role_replay", |b| {
        b.iter(|| {
            arrange_explicit_arcs(
                &[
                    arc_loop_outer_upper.clone(),
                    arc_loop_outer_lower.clone(),
                    arc_loop_inner_upper.clone(),
                    arc_loop_inner_lower.clone(),
                ],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.loop_roles)
        })
    });
    c.bench_function("explicit_circular_arc_exact_tangents", |b| {
        b.iter(|| (explicit_arc.start_tangent(), explicit_arc.end_tangent()))
    });
    let explicit_half =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, -4), ArcDirection::Ccw)
            .unwrap();
    c.bench_function("explicit_circular_arc_certified_length", |b| {
        b.iter(|| explicit_half.certified_sweep_length())
    });
    c.bench_function("explicit_circular_arc_analytic_minor_length", |b| {
        b.iter(|| explicit_arc.certified_sweep_length())
    });
    c.bench_function("explicit_circular_arc_offset_exact", |b| {
        b.iter(|| {
            offset_explicit_arc(
                &explicit_arc,
                r(5),
                OffsetSide::Right,
                PredicatePolicy::STRICT,
            )
        })
    });

    let first = trace(1, p(0, 0), p(1000, 0));
    let second = trace(2, p(0, 6), p(1000, 6));
    c.bench_function("axis_aligned_trace_clearance_exact", |b| {
        b.iter(|| check_trace_clearance(&first, &second, &r(3), PredicatePolicy::STRICT))
    });

    let crossing = trace(2, p(500, -100), p(500, 100));
    c.bench_function("trace_no_short_exact_segment_predicate", |b| {
        b.iter(|| check_trace_clearance(&first, &crossing, &r(1), PredicatePolicy::STRICT))
    });

    let pad = strict_new!(PcbCircularPad; NetId(2), TraceLayer(0), p(500, 6), r(2)).unwrap();
    c.bench_function("trace_pad_clearance_exact", |b| {
        b.iter(|| check_trace_pad_clearance(&first, &pad, &r(3), PredicatePolicy::STRICT))
    });

    let via =
        strict_new!(PcbViaStack; NetId(2), TraceLayer(0), TraceLayer(2), p(500, 6), r(2)).unwrap();
    c.bench_function("trace_via_clearance_exact", |b| {
        b.iter(|| check_trace_via_clearance(&first, &via, &r(3), PredicatePolicy::STRICT))
    });
    c.bench_function("via_layer_transition_classification", |b| {
        b.iter(|| via.classify_layer_transition(4))
    });
    let overlapping_via =
        strict_new!(PcbViaStack; NetId(3), TraceLayer(1), TraceLayer(3), p(520, 6), r(2)).unwrap();
    c.bench_function("via_layer_span_relation", |b| {
        b.iter(|| via.classify_layer_span_with(&overlapping_via))
    });
    let drilled_via = strict_drilled_via!(
        NetId(2),
        TraceLayer(0),
        TraceLayer(2),
        p(500, 6),
        r(10),
        r(2),
    )
    .unwrap();
    c.bench_function("trace_via_drill_clearance_exact", |b| {
        b.iter(|| {
            check_trace_via_drill_clearance(&first, &drilled_via, &r(3), PredicatePolicy::STRICT)
        })
    });
    c.bench_function("via_drill_policy_classification", |b| {
        b.iter(|| drilled_via.classify_drill_policy(&r(3), PredicatePolicy::STRICT))
    });
    let via_fabrication_policy = ViaFabricationPolicy::through_only(4, r(24), r(3), r(6));
    c.bench_function("via_fabrication_policy_certification", |b| {
        b.iter(|| {
            certify_via_fabrication_policy(
                &drilled_via,
                &via_fabrication_policy,
                PredicatePolicy::STRICT,
            )
        })
    });

    let rect = strict_new!(PcbRectPad; NetId(2), TraceLayer(0), p(500, 6), r(10), r(2)).unwrap();
    c.bench_function("trace_rect_pad_clearance_exact", |b| {
        b.iter(|| check_trace_rect_pad_clearance(&first, &rect, &r(3), PredicatePolicy::STRICT))
    });

    let cardinal_rect = strict_new!(PcbCardinalRectPad;
        NetId(2),
        TraceLayer(0),
        p(500, 6),
        r(10),
        r(2),
        CardinalRotation::Deg90,
    )
    .unwrap();
    c.bench_function("trace_cardinal_rect_pad_clearance_exact", |b| {
        b.iter(|| {
            check_trace_cardinal_rect_pad_clearance(
                &first,
                &cardinal_rect,
                &r(3),
                PredicatePolicy::STRICT,
            )
        })
    });
    let rounded_rect =
        strict_new!(PcbRoundedRectPad; NetId(2), TraceLayer(0), p(500, 8), r(10), r(4), r(2))
            .unwrap();
    c.bench_function("trace_rounded_rect_pad_clearance_exact", |b| {
        b.iter(|| {
            check_trace_rounded_rect_pad_clearance(
                &first,
                &rounded_rect,
                &r(3),
                PredicatePolicy::STRICT,
            )
        })
    });
    let oriented_rect = PcbOrientedRectPad::new(
        NetId(2),
        TraceLayer(0),
        p(500, 6),
        r(10),
        r(4),
        Point2::new(rq(3, 5), rq(4, 5)),
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let oriented_trace = strict_new!(PcbTrace;
        NetId(1),
        TraceLayer(0),
        strict_new!(SweptLineSegment;
            strict_segment!(pq(2442, 5, 11, 5), pq(2502, 5, 91, 5)),
            r(2),
        )
        .unwrap(),
    );
    c.bench_function("trace_oriented_rect_pad_clearance_exact", |b| {
        b.iter(|| {
            check_trace_oriented_rect_pad_clearance(
                &oriented_trace,
                &oriented_rect,
                &r(3),
                PredicatePolicy::STRICT,
            )
        })
    });
    let obround_pad = strict_new!(PcbObroundPad;
        NetId(2),
        TraceLayer(0),
        strict_segment!(p(480, 0), p(520, 30)),
        r(8),
    )
    .unwrap();
    c.bench_function("trace_obround_pad_clearance_exact", |b| {
        b.iter(|| {
            check_trace_obround_pad_clearance(
                &oriented_trace,
                &obround_pad,
                &r(3),
                PredicatePolicy::STRICT,
            )
        })
    });
    let convex_pad = strict_new!(PcbConvexPad;
        NetId(2),
        TraceLayer(0),
        vec![p(500, 12), p(516, 0), p(500, -12), p(484, 0)],
    )
    .unwrap();
    c.bench_function("trace_convex_pad_clearance_exact", |b| {
        b.iter(|| {
            check_trace_convex_pad_clearance(
                &oriented_trace,
                &convex_pad,
                &r(3),
                PredicatePolicy::STRICT,
            )
        })
    });
    let orthogonal_pad = strict_new!(PcbOrthogonalPad;
        NetId(2),
        TraceLayer(0),
        vec![
            p(480, -20),
            p(520, -20),
            p(520, 0),
            p(500, 0),
            p(500, 20),
            p(480, 20),
        ],
    )
    .unwrap();
    c.bench_function("trace_orthogonal_pad_clearance_exact", |b| {
        b.iter(|| {
            check_trace_orthogonal_pad_clearance(
                &oriented_trace,
                &orthogonal_pad,
                &r(3),
                PredicatePolicy::STRICT,
            )
        })
    });
    let board = strict_new!(PcbBoardOutline; p(-100, -100), p(1100, 100)).unwrap();
    c.bench_function("trace_board_edge_clearance_exact", |b| {
        b.iter(|| check_trace_board_clearance(&first, &board, &r(25), PredicatePolicy::STRICT))
    });
    let convex_board = strict_new!(PcbConvexBoardOutline; vec![
        p(-100, -100),
        p(1100, -100),
        p(1200, 100),
        p(-100, 100),
    ])
    .unwrap();
    c.bench_function("trace_convex_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_trace_convex_board_clearance(
                &first,
                &convex_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    let orthogonal_board = strict_new!(PcbOrthogonalBoardOutline; vec![
        p(-100, -100),
        p(1100, -100),
        p(1100, 100),
        p(700, 100),
        p(700, 40),
        p(300, 40),
        p(300, 100),
        p(-100, 100),
    ])
    .unwrap();
    c.bench_function("trace_orthogonal_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_trace_orthogonal_board_clearance(
                &first,
                &orthogonal_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    let circular_board = strict_new!(PcbCircularBoardOutline; p(500, 0), r(600)).unwrap();
    c.bench_function("trace_circular_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_trace_circular_board_clearance(
                &oriented_trace,
                &circular_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("via_drill_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_via_drill_board_clearance(&drilled_via, &board, &r(25), PredicatePolicy::STRICT)
        })
    });
    c.bench_function("circular_pad_board_edge_clearance_exact", |b| {
        b.iter(|| check_circular_pad_board_clearance(&pad, &board, &r(25), PredicatePolicy::STRICT))
    });
    c.bench_function("circular_pad_circular_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_circular_pad_circular_board_clearance(
                &pad,
                &circular_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    let obround_board =
        strict_new!(PcbObroundBoardOutline; strict_segment!(p(0, 0), p(1000, 0)), r(600)).unwrap();
    c.bench_function("trace_obround_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_trace_obround_board_clearance(
                &oriented_trace,
                &obround_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("circular_pad_obround_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_circular_pad_obround_board_clearance(
                &pad,
                &obround_board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("rect_pad_board_edge_clearance_exact", |b| {
        b.iter(|| check_rect_pad_board_clearance(&rect, &board, &r(25), PredicatePolicy::STRICT))
    });
    c.bench_function("cardinal_rect_pad_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_cardinal_rect_pad_board_clearance(
                &cardinal_rect,
                &board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("rounded_rect_pad_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_rounded_rect_pad_board_clearance(
                &rounded_rect,
                &board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("oriented_rect_pad_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_oriented_rect_pad_board_clearance(
                &oriented_rect,
                &board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("obround_pad_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_obround_pad_board_clearance(&obround_pad, &board, &r(25), PredicatePolicy::STRICT)
        })
    });
    c.bench_function("convex_pad_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_convex_pad_board_clearance(&convex_pad, &board, &r(25), PredicatePolicy::STRICT)
        })
    });
    c.bench_function("orthogonal_pad_board_edge_clearance_exact", |b| {
        b.iter(|| {
            check_orthogonal_pad_board_clearance(
                &orthogonal_pad,
                &board,
                &r(25),
                PredicatePolicy::STRICT,
            )
        })
    });

    let current_length = r(1000);
    let target_length = r(1250);
    let extra_length = r(250);
    c.bench_function("length_match_problem_construction", |b| {
        b.iter(|| {
            length_match_problem(
                black_box(current_length.clone()),
                black_box(target_length.clone()),
                black_box(extra_length.clone()),
            )
        })
    });
    let model = length_match_problem(current_length, target_length, extra_length);
    c.bench_function("length_match_hypersolve_certification", |b| {
        b.iter(|| certify_length_extension(&model))
    });

    let tune_source = strict_segment!(p(0, 0), p(1000, 0));
    let first_pair_route = vec![
        strict_segment!(p(0, 0), p(600, 0)),
        strict_segment!(p(600, 0), p(600, 120)),
    ];
    let second_pair_route = vec![strict_segment!(p(0, 20), p(700, 20))];
    c.bench_function("differential_pair_skew_certification", |b| {
        b.iter(|| {
            certify_differential_pair_skew(
                &first_pair_route,
                &second_pair_route,
                r(20),
                PredicatePolicy::STRICT,
            )
        })
    });
    let feed_route = vec![
        strict_segment!(p(0, 0), p(500, 0)),
        strict_segment!(p(500, 0), p(500, 250)),
    ];
    c.bench_function("constant_feed_time_certification", |b| {
        b.iter(|| certify_constant_feed_time(&feed_route, r(250), r(3), PredicatePolicy::STRICT))
    });
    let mixed_radius = (r(10) / Real::pi()).unwrap();
    let mixed_feed_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(740, 0))),
        FeedPathElement::ExplicitArc(
            strict_new!(ExplicitCircularArc;
                p(0, 0),
                mixed_radius.clone(),
                Point2::new(mixed_radius.clone(), r(0)),
                Point2::new(-mixed_radius, r(0)),
                ArcDirection::Ccw,
            )
            .unwrap(),
        ),
    ];
    c.bench_function("mixed_path_constant_feed_time_certification", |b| {
        b.iter(|| {
            certify_constant_feed_time_for_path(
                &mixed_feed_route,
                r(250),
                r(3),
                PredicatePolicy::STRICT,
            )
        })
    });
    let acceleration_triangular_route = vec![strict_segment!(p(0, 0), p(9, 0))];
    c.bench_function("acceleration_limited_feed_time_triangular", |b| {
        b.iter(|| {
            certify_acceleration_limited_feed_time(
                &acceleration_triangular_route,
                r(10),
                r(4),
                r(3),
                PredicatePolicy::STRICT,
            )
        })
    });
    let mixed_accel_radius = (r(4) / Real::pi()).unwrap();
    let mixed_acceleration_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(5, 0))),
        FeedPathElement::ExplicitArc(
            strict_new!(ExplicitCircularArc;
                p(0, 0),
                mixed_accel_radius.clone(),
                Point2::new(mixed_accel_radius.clone(), r(0)),
                Point2::new(-mixed_accel_radius, r(0)),
                ArcDirection::Ccw,
            )
            .unwrap(),
        ),
    ];
    c.bench_function("mixed_path_acceleration_limited_feed_time", |b| {
        b.iter(|| {
            certify_acceleration_limited_feed_time_for_path(
                &mixed_acceleration_route,
                r(10),
                r(4),
                r(3),
                PredicatePolicy::STRICT,
            )
        })
    });
    let acceleration_feed_route = vec![strict_segment!(p(0, 0), p(1500, 0))];
    c.bench_function("acceleration_limited_feed_time_trapezoidal", |b| {
        b.iter(|| {
            certify_acceleration_limited_feed_time(
                &acceleration_feed_route,
                r(100),
                r(10),
                r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    let jerk_feed_route = vec![strict_segment!(p(0, 0), p(4000, 0))];
    c.bench_function("symmetric_jerk_limited_feed_time", |b| {
        b.iter(|| {
            certify_symmetric_jerk_limited_feed_time(
                &jerk_feed_route,
                r(400),
                r(100),
                r(16),
                r(20),
                PredicatePolicy::STRICT,
            )
        })
    });
    let mixed_jerk_radius = (r(10) / Real::pi()).unwrap();
    let mixed_jerk_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(3990, 0))),
        FeedPathElement::ExplicitArc(
            strict_new!(ExplicitCircularArc;
                p(0, 0),
                mixed_jerk_radius.clone(),
                Point2::new(mixed_jerk_radius.clone(), r(0)),
                Point2::new(-mixed_jerk_radius, r(0)),
                ArcDirection::Ccw,
            )
            .unwrap(),
        ),
    ];
    c.bench_function("mixed_path_symmetric_jerk_limited_feed_time", |b| {
        b.iter(|| {
            certify_symmetric_jerk_limited_feed_time_for_path(
                &mixed_jerk_route,
                r(400),
                r(100),
                r(16),
                r(20),
                PredicatePolicy::STRICT,
            )
        })
    });
    let corner_lookahead_spans = vec![
        TangentSpan::from_line_segment(&strict_segment!(p(0, 0), p(100, 0))),
        TangentSpan::from_line_segment(&strict_segment!(p(100, 0), p(100, 100))),
        TangentSpan::from_line_segment(&strict_segment!(p(100, 100), p(150, 100))),
    ];
    c.bench_function("corner_lookahead_feed_limit_certification", |b| {
        b.iter(|| {
            certify_corner_lookahead_limits(
                &corner_lookahead_spans,
                r(10),
                r(20),
                r(25),
                r(4),
                PredicatePolicy::STRICT,
            )
        })
    });
    let lookahead_route = vec![
        FeedPathElement::Line(strict_segment!(p(0, 0), p(100, 0))),
        FeedPathElement::Line(strict_segment!(p(100, 0), p(100, 100))),
        FeedPathElement::Line(strict_segment!(p(100, 100), p(150, 100))),
    ];
    let lookahead_schedule = LookaheadFeedSchedule {
        entry_feed: r(0),
        corner_feeds: vec![r(10), r(10)],
        corner_radii: vec![r(4), r(4)],
        exit_feed: r(0),
    };
    c.bench_function("lookahead_feed_schedule_certification", |b| {
        b.iter(|| {
            certify_lookahead_feed_schedule(
                &lookahead_route,
                &corner_lookahead_spans,
                &lookahead_schedule,
                r(20),
                r(25),
                PredicatePolicy::STRICT,
            )
        })
    });
    let jerk_ramp_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(5000, 0),))];
    let jerk_ramp = JerkRampSpanProposal {
        start_feed: r(0),
        end_feed: r(100),
        start_acceleration: r(1),
        end_acceleration: r(1),
        traversal_time: r(100),
    };
    c.bench_function("jerk_ramp_feed_schedule_certification", |b| {
        b.iter(|| {
            certify_jerk_ramp_feed_schedule(
                &jerk_ramp_route,
                std::slice::from_ref(&jerk_ramp),
                r(100),
                r(1),
                r(1),
                PredicatePolicy::STRICT,
            )
        })
    });
    let multi_phase_jerk_route = vec![FeedPathElement::Line(strict_segment!(p(0, 0), p(200, 0),))];
    let multi_phase_jerk = vec![vec![
        JerkRampPhaseProposal {
            path_length: rq(100, 3),
            ramp: JerkRampSpanProposal {
                start_feed: r(0),
                end_feed: r(10),
                start_acceleration: r(0),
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
                end_acceleration: r(0),
                traversal_time: r(10),
            },
        },
    ]];
    c.bench_function("multi_phase_jerk_ramp_schedule_certification", |b| {
        b.iter(|| {
            certify_multi_phase_jerk_ramp_feed_schedule(
                &multi_phase_jerk_route,
                &multi_phase_jerk,
                r(20),
                r(2),
                r(1),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("single_detour_meander_exact_build", |b| {
        b.iter(|| {
            single_detour_meander(
                &tune_source,
                r(250),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("multi_detour_meander_exact_build", |b| {
        b.iter(|| {
            multi_detour_meander(
                &tune_source,
                r(250),
                4,
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("alternating_detour_meander_exact_build", |b| {
        b.iter(|| {
            alternating_detour_meander(
                &tune_source,
                r(250),
                4,
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("nonuniform_detour_meander_exact_build", |b| {
        b.iter(|| {
            nonuniform_detour_meander(
                &tune_source,
                vec![r(25), r(75), r(50)],
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        })
    });
    let meander_obstacles = vec![MeanderObstacle {
        min: p(-10, 20),
        max: p(300, 40),
    }];
    c.bench_function("obstacle_aware_detour_meander_exact_build", |b| {
        b.iter(|| {
            obstacle_aware_detour_meander(
                &tune_source,
                r(250),
                4,
                OffsetSide::Left,
                meander_obstacles.clone(),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("meander_placement_slot_classification", |b| {
        b.iter(|| {
            classify_meander_placement_slots(
                &tune_source,
                r(25),
                4,
                OffsetSide::Left,
                meander_obstacles.clone(),
                PredicatePolicy::STRICT,
            )
        })
    });
    let meander_keepouts = vec![MeanderKeepout::Circular {
        center: p(100, 25),
        radius: r(20),
    }];
    c.bench_function("keepout_aware_detour_meander_exact_build", |b| {
        b.iter(|| {
            keepout_aware_detour_meander(
                &tune_source,
                r(250),
                4,
                OffsetSide::Left,
                meander_keepouts.clone(),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("meander_keepout_slot_classification", |b| {
        b.iter(|| {
            classify_meander_placement_slots_with_keepouts(
                &tune_source,
                r(25),
                4,
                OffsetSide::Left,
                meander_keepouts.clone(),
                PredicatePolicy::STRICT,
            )
        })
    });
    let arbitrary_meander_candidates = vec![
        MeanderPlacementCandidate {
            base: strict_segment!(p(0, 0), p(150, 0)),
            amplitude: r(10),
        },
        MeanderPlacementCandidate {
            base: strict_segment!(p(175, 0), p(450, 0)),
            amplitude: r(35),
        },
        MeanderPlacementCandidate {
            base: strict_segment!(p(500, 0), p(1000, 0)),
            amplitude: r(20),
        },
    ];
    c.bench_function("meander_candidate_slot_classification", |b| {
        b.iter(|| {
            classify_meander_candidate_slots(
                arbitrary_meander_candidates.clone(),
                OffsetSide::Left,
                meander_obstacles.clone(),
                PredicatePolicy::STRICT,
            )
        })
    });

    let route_record = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(3),
        layer: TraceLayer(1),
        start_x: 0,
        start_y: 0,
        end_x: 1000,
        end_y: 0,
        width: 8,
        grid_denominator: 10,
    })
    .unwrap();
    c.bench_function("specctra_trace_record_exact_import", |b| {
        b.iter(|| import_specctra_trace_record(&route_record, PredicatePolicy::STRICT))
    });
    let via_record = specctra_grid_via_record(SpecctraGridViaRecord {
        net: NetId(3),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(3),
        x: 1000,
        y: 0,
        land_diameter: 24,
        drill_diameter: 10,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 10,
    })
    .unwrap();
    c.bench_function("specctra_via_record_exact_import", |b| {
        b.iter(|| import_specctra_via_record(&via_record, PredicatePolicy::STRICT))
    });

    let route_text = serialize_specctra_grid_trace_records(&[SpecctraGridTraceRecord {
        net: NetId(3),
        layer: TraceLayer(1),
        start_x: 0,
        start_y: 0,
        end_x: 1000,
        end_y: 0,
        width: 8,
        grid_denominator: 10,
    }]);
    c.bench_function("specctra_grid_route_text_parse", |b| {
        b.iter(|| parse_specctra_grid_trace_records(&route_text))
    });
    let route_batch = (0..256)
        .map(|index| SpecctraGridTraceRecord {
            net: NetId(index % 16),
            layer: TraceLayer((index % 4) as u16),
            start_x: i64::from(index) * 10,
            start_y: i64::from(index % 8) * 10,
            end_x: i64::from(index + 1) * 10,
            end_y: i64::from(index % 8) * 10,
            width: 8,
            grid_denominator: 10,
        })
        .collect::<Vec<_>>();
    let route_batch_text = serialize_specctra_grid_trace_records(&route_batch);
    c.bench_function("specctra_grid_route_text_parse_256", |b| {
        b.iter(|| parse_specctra_grid_trace_records(&route_batch_text))
    });
    let via_record_text = SpecctraGridViaRecord {
        net: NetId(3),
        start_layer: TraceLayer(0),
        end_layer: TraceLayer(3),
        x: 1000,
        y: 0,
        land_diameter: 24,
        drill_diameter: 10,
        drill_intent: ViaDrillIntent::Plated,
        grid_denominator: 10,
    };
    let via_text = serialize_specctra_grid_via_records(&[via_record_text]);
    c.bench_function("specctra_grid_via_text_parse", |b| {
        b.iter(|| parse_specctra_grid_route_records(&via_text))
    });
    let arc_record_text = SpecctraGridArcWireRecord {
        net: NetId(3),
        layer: TraceLayer(1),
        center_x: 1000,
        center_y: 500,
        start_x: 1000,
        start_y: 0,
        end_x: 1500,
        end_y: 500,
        radius: 500,
        direction: ArcDirection::Ccw,
        width: 8,
        grid_denominator: 10,
    };
    let arc_text = serialize_specctra_grid_arc_wire_records(&[arc_record_text]);
    c.bench_function("specctra_grid_arc_wire_text_parse", |b| {
        b.iter(|| parse_specctra_grid_route_records(&arc_text))
    });
    c.bench_function("specctra_grid_arc_wire_exact_lift", |b| {
        b.iter(|| specctra_grid_arc_wire_record(arc_record_text, PredicatePolicy::STRICT))
    });
    let mixed_text = serialize_specctra_grid_route_records(&hyperpath::SpecctraGridRouteRecords {
        net_aliases: vec![SpecctraNetAlias {
            net: NetId(3),
            name: "CLK_P".to_owned(),
        }],
        layer_aliases: vec![SpecctraLayerAlias {
            layer: TraceLayer(1),
            name: "F_Cu".to_owned(),
        }],
        traces: vec![SpecctraGridTraceRecord {
            net: NetId(3),
            layer: TraceLayer(1),
            start_x: 0,
            start_y: 0,
            end_x: 1000,
            end_y: 0,
            width: 8,
            grid_denominator: 10,
        }],
        vias: vec![via_record_text],
        arcs: vec![arc_record_text],
        keepouts: vec![SpecctraGridKeepoutRecord {
            layer: Some(TraceLayer(1)),
            shape: SpecctraGridKeepoutShape::Polygon {
                vertices: vec![
                    (400, 100),
                    (700, 100),
                    (700, 200),
                    (550, 200),
                    (550, 350),
                    (400, 350),
                ],
            },
            grid_denominator: 10,
        }],
        rules: vec![hyperpath::SpecctraGridRouteRuleRecord {
            net: Some(NetId(3)),
            layer: Some(TraceLayer(1)),
            clearance: 6,
            width: 8,
            grid_denominator: 10,
        }],
    });
    c.bench_function("specctra_grid_mixed_route_text_parse", |b| {
        b.iter(|| parse_specctra_grid_route_records(&mixed_text))
    });
    let keepout_text = serialize_specctra_grid_keepout_records(&[SpecctraGridKeepoutRecord {
        layer: Some(TraceLayer(1)),
        shape: SpecctraGridKeepoutShape::Rect {
            min_x: -100,
            min_y: -50,
            max_x: 100,
            max_y: 50,
        },
        grid_denominator: 10,
    }]);
    c.bench_function("specctra_grid_keepout_text_parse", |b| {
        b.iter(|| parse_specctra_grid_route_records(&keepout_text))
    });
    let exact_keepout = SpecctraGridKeepoutRecord {
        layer: None,
        shape: SpecctraGridKeepoutShape::Circle {
            x: 100,
            y: 200,
            radius: 50,
        },
        grid_denominator: 10,
    };
    c.bench_function("specctra_grid_keepout_exact_lift", |b| {
        b.iter(|| specctra_grid_keepout_record(exact_keepout.clone(), PredicatePolicy::STRICT))
    });
    let route_rule_text = hyperpath::serialize_specctra_grid_route_rule_records(&[
        hyperpath::SpecctraGridRouteRuleRecord {
            net: Some(NetId(3)),
            layer: Some(TraceLayer(1)),
            clearance: 6,
            width: 8,
            grid_denominator: 10,
        },
    ]);
    c.bench_function("specctra_grid_route_rule_text_parse", |b| {
        b.iter(|| parse_specctra_grid_route_records(&route_rule_text))
    });
    let route_rule_record = hyperpath::SpecctraGridRouteRuleRecord {
        net: Some(NetId(3)),
        layer: Some(TraceLayer(1)),
        clearance: 6,
        width: 8,
        grid_denominator: 10,
    };
    c.bench_function("specctra_grid_route_rule_exact_lift", |b| {
        b.iter(|| hyperpath::specctra_grid_route_rule_record(route_rule_record))
    });
    let audited_trace = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(3),
        layer: TraceLayer(1),
        start_x: 0,
        start_y: 0,
        end_x: 1000,
        end_y: 0,
        width: 8,
        grid_denominator: 10,
    })
    .unwrap();
    let audited_rule = hyperpath::specctra_grid_route_rule_record(route_rule_record).unwrap();
    c.bench_function("specctra_route_rule_width_audit", |b| {
        b.iter(|| {
            hyperpath::audit_specctra_route_rule_widths(
                std::slice::from_ref(&audited_trace),
                &[],
                std::slice::from_ref(&audited_rule),
                PredicatePolicy::STRICT,
            )
        })
    });
    let audited_second_trace = specctra_grid_trace_record(SpecctraGridTraceRecord {
        net: NetId(4),
        layer: TraceLayer(1),
        start_x: 0,
        start_y: 100,
        end_x: 1000,
        end_y: 100,
        width: 8,
        grid_denominator: 10,
    })
    .unwrap();
    let audited_clearance_rule =
        hyperpath::specctra_grid_route_rule_record(hyperpath::SpecctraGridRouteRuleRecord {
            net: None,
            layer: Some(TraceLayer(1)),
            clearance: 6,
            width: 8,
            grid_denominator: 10,
        })
        .unwrap();
    c.bench_function("specctra_trace_rule_clearance_audit", |b| {
        b.iter(|| {
            hyperpath::audit_specctra_trace_rule_clearances(
                &[audited_trace.clone(), audited_second_trace.clone()],
                std::slice::from_ref(&audited_clearance_rule),
                PredicatePolicy::STRICT,
            )
        })
    });
    let exact_polygon_keepout = SpecctraGridKeepoutRecord {
        layer: Some(TraceLayer(1)),
        shape: SpecctraGridKeepoutShape::Polygon {
            vertices: vec![(0, 0), (60, 0), (60, 20), (20, 20), (20, 60), (0, 60)],
        },
        grid_denominator: 10,
    };
    c.bench_function("specctra_grid_polygon_keepout_exact_lift", |b| {
        b.iter(|| {
            specctra_grid_keepout_record(exact_polygon_keepout.clone(), PredicatePolicy::STRICT)
        })
    });
    let envelope_path_text = concat!(
        "(session \"bench board\"",
        " (metadata (ignored yes))",
        " (routes",
        "  (net 3 \"CLK P\")",
        "  (layer 1 \"F.Cu signal\")",
        "  (wire (net 3) (path 1 8 0 0 1000 0 1000 500 1500 500) (grid 10))",
        "  (via (net 3) (layers 0 3) (at 1000 0) (land 24) (drill 10) (intent plated) (grid 10))))",
    );
    c.bench_function("specctra_envelope_path_route_text_parse", |b| {
        b.iter(|| parse_specctra_grid_route_records(envelope_path_text))
    });

    let offset_source = strict_segment!(p(0, 0), p(1000, 0));
    c.bench_function("axis_aligned_line_offset_exact", |b| {
        b.iter(|| {
            offset_axis_aligned_segment(
                &offset_source,
                r(25),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        })
    });
    let pocket = strict_new!(RectangularPocket; p(0, 0), p(10_000, 6_000)).unwrap();
    c.bench_function("rectangular_pocket_offset_ring_schedule", |b| {
        b.iter(|| rectangular_pocket_rings(&pocket, r(125), r(250), 128, PredicatePolicy::STRICT))
    });
    c.bench_function("rectangular_pocket_link_graph_immediate", |b| {
        b.iter(|| {
            rectangular_pocket_link_graph(
                pocket.clone(),
                r(125),
                r(250),
                24,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("rectangular_additive_bead_schedule", |b| {
        b.iter(|| {
            rectangular_beads(
                &pocket,
                BeadFillAxis::Horizontal,
                r(400),
                r(350),
                256,
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("rectangular_serpentine_infill_graph_immediate", |b| {
        b.iter(|| {
            rectangular_serpentine_infill_graph(
                pocket.clone(),
                BeadFillAxis::Horizontal,
                r(400),
                r(350),
                256,
                PredicatePolicy::STRICT,
            )
        })
    });
    let support_overhang =
        strict_new!(RectangularPocket; p(1_000, 1_000), p(3_000, 2_000)).unwrap();
    let support_base = strict_new!(RectangularPocket; p(0, 0), p(10_000, 6_000)).unwrap();
    c.bench_function("rectangular_support_footprint_plan", |b| {
        b.iter(|| {
            rectangular_support_footprint(
                support_overhang.clone(),
                support_base.clone(),
                r(125),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("rectangular_region_intersection", |b| {
        b.iter(|| {
            intersect_rectangular_regions(
                support_base.clone(),
                support_overhang.clone(),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("rectangular_region_subtraction", |b| {
        b.iter(|| {
            subtract_rectangular_region(
                support_base.clone(),
                support_overhang.clone(),
                PredicatePolicy::STRICT,
            )
        })
    });
    let rest_cutters = vec![
        strict_new!(RectangularPocket; p(1_000, 1_000), p(9_000, 5_000)).unwrap(),
        strict_new!(RectangularPocket; p(2_000, -1_000), p(4_000, 7_000)).unwrap(),
        strict_new!(RectangularPocket; p(6_000, 0), p(11_000, 6_000)).unwrap(),
    ];
    c.bench_function("rectangular_rest_material_graph", |b| {
        b.iter(|| {
            rectangular_rest_material_graph(
                pocket.clone(),
                rest_cutters.clone(),
                PredicatePolicy::STRICT,
            )
        })
    });

    let arc = CircularArc::cardinal(
        p(0, 0),
        r(100),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    c.bench_function("cardinal_arc_exact_tangents", |b| {
        b.iter(|| (arc.start_tangent(), arc.end_tangent()))
    });
    c.bench_function("cardinal_arc_offset_exact", |b| {
        b.iter(|| offset_cardinal_arc(&arc, r(10), OffsetSide::Right, PredicatePolicy::STRICT))
    });
}

criterion_group!(benches, path_predicates);
criterion_main!(benches);
