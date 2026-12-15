//! Polynomial and rational curves, mixed arrangements and PH certification.

use super::{Cases, p, pq, r, roles, rq};
use hyperlimit::PredicatePolicy;
use hyperpath::{
    ArcDirection, BezierParameter, CubicBezier, CubicPythagoreanHodograph,
    CurveArrangementCellFaceClass, ExplicitCircularArc, HigherOrderBezier,
    LineCubicAlgebraicPointDomain, LineCubicAlgebraicRootDomain,
    LineCubicBezierAlgebraicBreakpointSequenceClass,
    LineCubicBezierAlgebraicOverlapBreakpointSequenceClass, LineCubicBezierIntersectionClass,
    LineQuadraticBezierIntersectionClass,
    LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass,
    LineRationalQuadraticBezierArrangementReport, LineRationalQuadraticBezierIntersectionClass,
    MixedCurveFragmentSeparationClass, OffsetSide, QuadraticBezier, QuinticPythagoreanHodograph,
    RationalQuadraticBezier, arrange_cubic_beziers, arrange_line_segments_with_cubic_beziers,
    arrange_line_segments_with_mixed_beziers, arrange_line_segments_with_mixed_curves,
    arrange_line_segments_with_quadratic_beziers,
    arrange_line_segments_with_rational_quadratic_beziers, arrange_quadratic_beziers,
    arrange_rational_quadratic_beziers, certify_cubic_ph_inverse_length,
    certify_quintic_ph_g1_smoothing, certify_quintic_ph_inverse_length,
    intersect_axis_aligned_line_cubic_bezier, intersect_axis_aligned_line_quadratic_bezier,
    intersect_axis_aligned_line_rational_quadratic_bezier, intersect_line_cubic_bezier,
    intersect_line_rational_quadratic_bezier, offset_cubic_bezier_sample,
    offset_higher_order_bezier_sample, offset_quadratic_bezier_sample,
};

/// Replay the midpoint and supplied split schedule across families. Each
/// differential is taken on the source parameter. The fixed offsets test
/// one normal sample and make no claim about a complete offset curve.
pub(super) fn register(c: &mut impl Cases) {
    let bezier = QuadraticBezier::new(p(0, 0), p(500, 200), p(1000, 0));
    let half = BezierParameter::new(1, 2).unwrap();
    c.case(
        "quadratic_bezier_exact_eval",
        || bezier.eval(half),
        |v| assert_eq!(*v, p(500, 100)),
    );
    c.case(
        "quadratic_bezier_exact_hodograph",
        || bezier.derivative(half),
        |v| assert_eq!(*v, p(1000, 0)),
    );
    c.case(
        "quadratic_bezier_exact_speed_squared",
        || bezier.speed_squared(half),
        |v| assert_eq!(*v, r(1_000_000)),
    );

    let line_quadratic_line = strict_segment!(p(0, 0), p(1000, 0));
    c.case(
        "line_quadratic_bezier_exact_events",
        || {
            intersect_axis_aligned_line_quadratic_bezier(
                &line_quadratic_line,
                &bezier,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.class, LineQuadraticBezierIntersectionClass::TwoPoints);
            assert_eq!(v.intersections.len(), 2)
        },
    );
    c.fallible(
        "line_quadratic_bezier_arrangement_cleanup",
        || {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_line),
                std::slice::from_ref(&bezier),
                PredicatePolicy::STRICT,
            )
        },
        |v| roles(&v.cell_graph.loop_roles, 1, 0, 1),
    );

    let line_quadratic_cell_line = strict_segment!(p(0, 0), p(1000, 0));
    let line_quadratic_cell_curve = QuadraticBezier::new(p(0, 0), p(500, 1000), p(1000, 0));
    c.fallible(
        "line_quadratic_bezier_exact_cell_graph",
        || {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_cell_line),
                std::slice::from_ref(&line_quadratic_cell_curve),
                PredicatePolicy::STRICT,
            )
        },
        |v| roles(&v.cell_graph.loop_roles, 1, 0, 1),
    );

    let line_quadratic_diagonal_line = strict_segment!(p(0, 100), p(400, 300));
    let line_quadratic_diagonal_curve = QuadraticBezier::new(p(0, 0), p(200, 400), p(400, 0));
    c.fallible(
        "line_quadratic_bezier_general_line_exact_cell_graph",
        || {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_diagonal_line),
                std::slice::from_ref(&line_quadratic_diagonal_curve),
                PredicatePolicy::STRICT,
            )
        },
        |v| roles(&v.cell_graph.loop_roles, 1, 0, 1),
    );

    let line_quadratic_overlap_line = strict_segment!(p(250, 0), p(750, 0));
    let line_quadratic_overlap_curve = QuadraticBezier::new(p(0, 0), p(500, 0), p(1000, 0));
    c.fallible(
        "line_quadratic_bezier_overlap_promotion",
        || {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_overlap_line),
                std::slice::from_ref(&line_quadratic_overlap_curve),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(
                v.events[0].class,
                LineQuadraticBezierIntersectionClass::Overlap
            );
            assert_eq!(v.bezier_fragments.len(), 3)
        },
    );

    let line_quadratic_nonlinear_overlap_line = strict_segment!(p(250, 0), p(750, 0));
    let line_quadratic_nonlinear_overlap_curve =
        QuadraticBezier::new(p(0, 0), p(300, 0), p(1000, 0));
    c.fallible(
        "line_quadratic_bezier_nonlinear_overlap_promotion",
        || {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_nonlinear_overlap_line),
                std::slice::from_ref(&line_quadratic_nonlinear_overlap_curve),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(
                v.events[0].class,
                LineQuadraticBezierIntersectionClass::Overlap
            );
            assert_eq!(v.bezier_fragments.len(), 3)
        },
    );

    let line_quadratic_general_nonlinear_overlap_line =
        strict_segment!(pq(9, 16, 9, 16), pq(33, 16, 33, 16));
    let line_quadratic_general_nonlinear_overlap_curve =
        QuadraticBezier::new(p(0, 0), p(1, 1), p(3, 3));
    c.fallible(
        "line_quadratic_bezier_general_nonlinear_overlap_promotion",
        || {
            arrange_line_segments_with_quadratic_beziers(
                std::slice::from_ref(&line_quadratic_general_nonlinear_overlap_line),
                std::slice::from_ref(&line_quadratic_general_nonlinear_overlap_curve),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(
                v.events[0].class,
                LineQuadraticBezierIntersectionClass::Overlap
            );
            assert_eq!(v.bezier_fragments.len(), 3)
        },
    );

    let bezier_events = vec![vec![
        BezierParameter::new(1, 4).unwrap(),
        BezierParameter::new(1, 2).unwrap(),
        BezierParameter::new(3, 4).unwrap(),
    ]];
    c.fallible(
        "quadratic_bezier_arrangement_split_cleanup",
        || {
            arrange_quadratic_beziers(
                std::slice::from_ref(&bezier),
                &bezier_events,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.fragments.len(), 4);
            assert_eq!(v.cell_graph.vertices.len(), 5)
        },
    );

    let quadratic_loop_upper = QuadraticBezier::new(p(0, 0), p(500, 1000), p(1000, 0));
    let quadratic_loop_lower = QuadraticBezier::new(p(1000, 0), p(500, -1000), p(0, 0));
    c.fallible(
        "quadratic_bezier_arrangement_exact_cell_graph",
        || {
            arrange_quadratic_beziers(
                &[quadratic_loop_upper.clone(), quadratic_loop_lower.clone()],
                &[vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| (report.cell_graph.faces, report.cell_graph.loop_roles))
        },
        |v| {
            assert_eq!(v.0.len(), 2);
            roles(&v.1, 1, 0, 1)
        },
    );

    loop_roles(c);
    conics(c, half, &bezier_events);

    let cubic = CubicBezier::new(p(0, 0), p(300, 300), p(700, 300), p(1000, 0));
    c.case(
        "cubic_bezier_exact_eval",
        || cubic.eval(half),
        |v| assert_eq!(*v, p(500, 225)),
    );
    c.case(
        "cubic_bezier_exact_hodograph",
        || cubic.derivative(half),
        |v| assert_eq!(*v, p(1050, 0)),
    );
    c.case(
        "cubic_bezier_exact_speed_squared",
        || cubic.speed_squared(half),
        |v| assert_eq!(*v, r(1_102_500)),
    );
    c.fallible(
        "cubic_bezier_arrangement_split_cleanup",
        || {
            arrange_cubic_beziers(
                std::slice::from_ref(&cubic),
                &bezier_events,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.fragments.len(), 4);
            assert_eq!(v.cell_graph.vertices.len(), 5)
        },
    );

    let cubic_loop_upper = CubicBezier::new(p(0, 0), p(0, 500), p(1000, 500), p(1000, 0));
    let cubic_loop_lower = CubicBezier::new(p(1000, 0), p(1000, -500), p(0, -500), p(0, 0));
    c.fallible(
        "cubic_bezier_arrangement_exact_cell_graph",
        || {
            arrange_cubic_beziers(
                &[cubic_loop_upper.clone(), cubic_loop_lower.clone()],
                &[vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph)
        },
        |v| roles(&v.loop_roles, 1, 0, 1),
    );

    mixed(c);
    cubic_intersections(c);

    let quintic = HigherOrderBezier::quintic(
        p(0, 0),
        p(200, 100),
        p(400, 200),
        p(600, 200),
        p(800, 100),
        p(1000, 0),
    );
    c.case(
        "higher_order_bezier_exact_eval",
        || quintic.eval(half),
        |v| assert_eq!(*v, pq(500, 1, 625, 4)),
    );
    c.case(
        "higher_order_bezier_exact_hodograph",
        || quintic.derivative(half),
        |v| assert_eq!(*v, p(1000, 0)),
    );
    c.case(
        "higher_order_bezier_exact_speed_squared",
        || quintic.speed_squared(half),
        |v| assert_eq!(*v, r(1_000_000)),
    );

    let ph = strict_new!(CubicPythagoreanHodograph; p(0, 0), r(1), r(0), r(0), r(1)).unwrap();
    c.case(
        "cubic_ph_exact_length",
        || ph.exact_length(),
        |v| assert_eq!(*v, rq(2, 3)),
    );
    c.fallible(
        "cubic_ph_inverse_length_certification",
        || certify_cubic_ph_inverse_length(&ph, rq(1, 3), half, PredicatePolicy::STRICT),
        |v| assert!(v.certification.all_satisfied()),
    );

    let quintic_ph =
        strict_new!(QuinticPythagoreanHodograph; p(0, 0), r(1), r(1), r(0), r(0), r(0), r(0))
            .unwrap();
    c.case(
        "quintic_ph_exact_length",
        || quintic_ph.exact_length(),
        |v| assert_eq!(*v, rq(7, 3)),
    );
    c.fallible(
        "quintic_ph_inverse_length_certification",
        || {
            certify_quintic_ph_inverse_length(
                &quintic_ph,
                rq(19, 24),
                half,
                PredicatePolicy::STRICT,
            )
        },
        |v| assert!(v.certification.all_satisfied()),
    );
    // For u(t) = 1 + t and v(t) = 0, integrate (1 + t)²
    // from zero to one. The endpoint is (7/3, 0).
    c.fallible(
        "quintic_ph_g1_smoothing_endpoint_violation",
        || {
            certify_quintic_ph_g1_smoothing(
                &quintic_ph,
                p(0, 0),
                p(1, 0),
                p(7, 3),
                p(4, 0),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            let rows = &v.certification.rows;
            assert_eq!(rows.len(), 8);
            for (index, row) in rows.iter().enumerate() {
                if matches!(index, 2 | 3) {
                    assert!(row.status.is_certified_violation());
                } else {
                    assert!(row.status.is_certified_satisfied());
                }
            }
        },
    );
    c.fallible(
        "quintic_ph_g1_smoothing_certified_join",
        || {
            certify_quintic_ph_g1_smoothing(
                &quintic_ph,
                p(0, 0),
                p(1, 0),
                pq(7, 3, 0, 1),
                p(4, 0),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.certification.rows.len(), 8);
            assert!(v.all_satisfied())
        },
    );
    c.fallible(
        "quadratic_bezier_offset_sample",
        || {
            offset_quadratic_bezier_sample(
                &bezier,
                half,
                r(25),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        },
        |v| assert_eq!(v.offset_point, Some(p(500, 125))),
    );
    c.fallible(
        "cubic_bezier_offset_sample",
        || {
            offset_cubic_bezier_sample(
                &cubic,
                half,
                r(25),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        },
        |v| assert_eq!(v.offset_point, Some(p(500, 250))),
    );
    c.fallible(
        "higher_order_bezier_offset_sample",
        || {
            offset_higher_order_bezier_sample(
                &quintic,
                half,
                r(25),
                OffsetSide::Left,
                PredicatePolicy::STRICT,
            )
        },
        |v| assert_eq!(v.offset_point, Some(pq(500, 1, 725, 4))),
    );
}

/// Test containment, reversed duplicate edges and parity at a tangent or
/// triple root. The nested pair has one hole. The ray fixtures have none.
fn loop_roles(c: &mut impl Cases) {
    let true_cubic_loop_outer_upper =
        CubicBezier::new(p(0, 0), p(0, 750), p(1000, 250), p(1000, 0));
    let true_cubic_loop_outer_lower =
        CubicBezier::new(p(1000, 0), p(1000, -750), p(0, -250), p(0, 0));
    let true_cubic_loop_inner_upper =
        CubicBezier::new(p(250, 0), p(250, 250), p(750, 125), p(750, 0));
    let true_cubic_loop_inner_lower =
        CubicBezier::new(p(750, 0), p(750, -250), p(250, -125), p(250, 0));
    c.fallible(
        "cubic_bezier_algebraic_loop_role_replay",
        || {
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
        },
        |v| roles(v, 1, 1, 2),
    );

    let duplicate_cubic_forward = CubicBezier::new(p(0, 0), p(250, 1000), p(750, 1000), p(1000, 0));
    let duplicate_cubic_reverse = CubicBezier::new(p(1000, 0), p(750, 1000), p(250, 1000), p(0, 0));
    c.fallible(
        "cubic_bezier_duplicate_span_cell_graph",
        || {
            arrange_cubic_beziers(
                &[
                    duplicate_cubic_forward.clone(),
                    duplicate_cubic_reverse.clone(),
                ],
                &[vec![], vec![]],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.edges)
        },
        |v| {
            assert_eq!(v.len(), 1);
            assert_eq!(v[0].fragments.len(), 2)
        },
    );

    let tangent_quadratic_left_upper = QuadraticBezier::new(p(-100, 0), p(0, 100), p(100, 0));
    let tangent_quadratic_left_lower = QuadraticBezier::new(p(100, 0), p(0, -100), p(-100, 0));
    let tangent_quadratic_right_upper = QuadraticBezier::new(p(300, 100), p(400, 300), p(500, 100));
    let tangent_quadratic_right_lower =
        QuadraticBezier::new(p(500, 100), p(400, -100), p(300, 100));
    c.fallible(
        "quadratic_bezier_tangent_ray_loop_roles",
        || {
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
        },
        |v| roles(v, 2, 0, 2),
    );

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
    c.fallible(
        "cubic_bezier_triple_root_ray_loop_roles",
        || {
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
        },
        |v| roles(v, 2, 0, 2),
    );
}

/// A retracing conic visits each end of the retained line twice. Its four
/// source parameters are ordered, but the projected line has two ties.
/// Keep both blockers and check the supporting data independently of
/// whether the direct predicate can materialize intersection points.
fn check_conic_visits(report: &LineRationalQuadraticBezierArrangementReport) {
    use LineRationalQuadraticBezierAlgebraicBreakpointSequenceClass::{Ambiguous, Ordered};
    assert_eq!(report.algebraic_breakpoints.len(), 4);
    assert_eq!(report.algebraic_breakpoint_orders.len(), 6);
    let sequences = &report.algebraic_breakpoint_sequences;
    assert_eq!(sequences.len(), 2);
    assert_eq!(sequences[0].class, Ordered);
    assert_eq!(sequences[1].class, Ambiguous);
    assert_eq!(sequences[1].blockers.len(), 2);
    assert_eq!(report.algebraic_source_spans.len(), 5);
    assert_eq!(report.algebraic_endpoint_envelopes.len(), 5);
}

/// Exercise positive weights below, at and above one, including closed
/// walks, collinear visits and analytic conic areas on either side of one.
fn conics(c: &mut impl Cases, half: BezierParameter, bezier_events: &[Vec<BezierParameter>]) {
    let conic =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 200), p(1000, 0), r(2)).unwrap();
    c.fallible(
        "rational_quadratic_bezier_exact_eval",
        || conic.eval(half),
        |v| assert_eq!(*v, pq(500, 1, 400, 3)),
    );
    c.fallible(
        "rational_quadratic_bezier_exact_hodograph",
        || conic.derivative(half),
        |v| assert_eq!(*v, pq(2000, 3, 0, 1)),
    );
    c.fallible(
        "rational_quadratic_bezier_exact_speed_squared",
        || conic.speed_squared(half),
        |v| assert_eq!(*v, rq(4_000_000, 9)),
    );
    c.fallible(
        "rational_quadratic_bezier_arrangement_split_cleanup",
        || {
            arrange_rational_quadratic_beziers(
                std::slice::from_ref(&conic),
                bezier_events,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.fragments.len(), 4);
            assert_eq!(v.cell_graph.vertices.len(), 5)
        },
    );

    let conic_loop_upper =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), r(2)).unwrap();
    let conic_loop_lower =
        strict_new!(RationalQuadraticBezier; p(1000, 0), p(500, -1000), p(0, 0), r(2)).unwrap();
    let nested_conic_loop_upper =
        strict_new!(RationalQuadraticBezier; p(250, 0), p(500, 375), p(750, 0), r(2)).unwrap();
    let nested_conic_loop_lower =
        strict_new!(RationalQuadraticBezier; p(750, 0), p(500, -375), p(250, 0), r(2)).unwrap();
    c.fallible(
        "rational_quadratic_bezier_loop_role_replay",
        || {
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
        },
        |v| roles(v, 1, 1, 2),
    );

    let line_conic =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), r(1)).unwrap();
    let line_conic_line = strict_segment!(p(0, 375), p(1000, 375));
    c.case(
        "line_rational_quadratic_bezier_exact_events",
        || {
            intersect_axis_aligned_line_rational_quadratic_bezier(
                &line_conic_line,
                &line_conic,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(
                v.class,
                LineRationalQuadraticBezierIntersectionClass::TwoPoints
            );
            assert_eq!(v.intersections.len(), 2)
        },
    );

    let line_conic_diagonal =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), r(1)).unwrap();
    let line_conic_diagonal_line = strict_segment!(p(0, 250), p(1000, 750));
    c.case(
        "line_rational_quadratic_bezier_general_line_exact_events",
        || {
            intersect_line_rational_quadratic_bezier(
                &line_conic_diagonal_line,
                &line_conic_diagonal,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(
                v.class,
                LineRationalQuadraticBezierIntersectionClass::TwoPoints
            );
            assert_eq!(v.intersections.len(), 2)
        },
    );

    let line_conic_general_overlap =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 500), p(1000, 1000), r(1)).unwrap();
    let line_conic_general_overlap_line = strict_segment!(p(250, 250), p(750, 750));
    c.fallible(
        "line_rational_quadratic_bezier_general_overlap_promotion",
        || {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_general_overlap_line),
                std::slice::from_ref(&line_conic_general_overlap),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(
                v.events[0].class,
                LineRationalQuadraticBezierIntersectionClass::Overlap
            );
            assert_eq!(v.conic_fragments.len(), 3)
        },
    );
    c.fallible(
        "line_rational_quadratic_bezier_arrangement_cleanup",
        || {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_line),
                std::slice::from_ref(&line_conic),
                PredicatePolicy::STRICT,
            )
        },
        |v| roles(&v.cell_graph.loop_roles, 1, 0, 1),
    );
    c.fallible(
        "line_rational_quadratic_bezier_exact_cell_graph",
        || {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_line),
                std::slice::from_ref(&line_conic),
                PredicatePolicy::STRICT,
            )
            .map(|report| (report.cell_graph.faces, report.cell_graph.loop_roles))
        },
        |v| {
            assert_eq!(v.0.len(), 2);
            roles(&v.1, 1, 0, 1)
        },
    );

    let line_conic_atan_area =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), rq(1, 2)).unwrap();
    let line_conic_atan_chord = strict_segment!(p(0, 0), p(1000, 0));
    c.fallible(
        "line_rational_quadratic_bezier_atan_cell_area",
        || {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_atan_chord),
                std::slice::from_ref(&line_conic_atan_area),
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.faces)
        },
        |v| {
            assert_eq!(v.len(), 2);
            assert!(
                v.iter()
                    .any(|face| face.class == CurveArrangementCellFaceClass::Bounded)
            );
            assert!(
                v.iter()
                    .any(|face| face.class == CurveArrangementCellFaceClass::Exterior)
            )
        },
    );

    let line_conic_log_area =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 1000), p(1000, 0), r(2)).unwrap();
    c.fallible(
        "line_rational_quadratic_bezier_log_cell_area",
        || {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_atan_chord),
                std::slice::from_ref(&line_conic_log_area),
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph.faces)
        },
        |v| {
            assert_eq!(v.len(), 2);
            assert!(
                v.iter()
                    .any(|face| face.class == CurveArrangementCellFaceClass::Bounded)
            );
            assert!(
                v.iter()
                    .any(|face| face.class == CurveArrangementCellFaceClass::Exterior)
            )
        },
    );

    let line_conic_overlap =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(500, 0), p(1000, 0), r(2)).unwrap();
    let line_conic_overlap_line = strict_segment!(pq(3500, 11, 0, 1), pq(7500, 11, 0, 1));
    c.fallible(
        "line_rational_quadratic_bezier_overlap_promotion",
        || {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_overlap_line),
                std::slice::from_ref(&line_conic_overlap),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(
                v.events[0].class,
                LineRationalQuadraticBezierIntersectionClass::Overlap
            );
            assert_eq!(v.conic_fragments.len(), 3)
        },
    );

    let line_conic_nonmonotone_overlap =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(1000, 0), p(0, 0), r(1)).unwrap();
    let line_conic_nonmonotone_line = strict_segment!(p(125, 0), p(375, 0));

    for name in [
        "line_rational_quadratic_bezier_algebraic_order_evidence",
        "line_rational_quadratic_bezier_algebraic_sequence_readiness",
        "line_rational_quadratic_bezier_algebraic_source_spans",
        "line_rational_quadratic_bezier_algebraic_endpoint_envelopes",
        "line_rational_quadratic_bezier_algebraic_envelope_extrema_replay",
    ] {
        c.fallible(
            name,
            || {
                arrange_line_segments_with_rational_quadratic_beziers(
                    std::slice::from_ref(&line_conic_nonmonotone_line),
                    std::slice::from_ref(&line_conic_nonmonotone_overlap),
                    PredicatePolicy::STRICT,
                )
            },
            |v| {
                check_conic_visits(v);
                assert_eq!(v.exact_algebraic_breakpoint_promotions.len(), 2);
                assert_eq!(v.algebraic_endpoint_envelopes[2].x_upper, r(500))
            },
        );
    }

    let line_conic_exact_root_overlap =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(8, 0), p(0, 0), r(1)).unwrap();
    let line_conic_exact_root_line = strict_segment!(p(0, 0), p(3, 0));
    c.fallible(
        "line_rational_quadratic_bezier_exact_algebraic_promotion",
        || {
            arrange_line_segments_with_rational_quadratic_beziers(
                std::slice::from_ref(&line_conic_exact_root_line),
                std::slice::from_ref(&line_conic_exact_root_overlap),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            check_conic_visits(v);
            assert_eq!(v.exact_algebraic_breakpoint_promotions.len(), 4);
            assert_eq!(v.algebraic_endpoint_envelopes[2].x_upper, r(4))
        },
    );
}

/// Check assembled cells, separated envelopes, mixed algebraic evidence
/// and an explicitly shared endpoint across two different curve families.
fn mixed(c: &mut impl Cases) {
    let mixed_family_line = strict_segment!(p(0, 0), p(2000, 0));
    let mixed_family_quadratic = QuadraticBezier::new(p(0, 0), p(200, 400), p(400, 0));
    let mixed_family_cubic = CubicBezier::new(p(800, 0), p(800, 300), p(1200, 300), p(1200, 0));
    let mixed_family_conic =
        strict_new!(RationalQuadraticBezier; p(1600, 0), p(1800, 400), p(2000, 0), r(2)).unwrap();
    c.fallible(
        "line_mixed_bezier_arrangement_exact_cell_graph",
        || {
            arrange_line_segments_with_mixed_beziers(
                std::slice::from_ref(&mixed_family_line),
                std::slice::from_ref(&mixed_family_quadratic),
                std::slice::from_ref(&mixed_family_cubic),
                std::slice::from_ref(&mixed_family_conic),
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph)
        },
        |v| roles(&v.loop_roles, 3, 0, 1),
    );

    let mixed_curve_line = strict_segment!(p(0, 0), p(2800, 0));
    let mixed_curve_arc =
        strict_new!(ExplicitCircularArc; p(200, 0), r(200), p(0, 0), p(400, 0), ArcDirection::Cw)
            .unwrap();
    let mixed_curve_quadratic = QuadraticBezier::new(p(800, 0), p(1000, 400), p(1200, 0));
    let mixed_curve_cubic = CubicBezier::new(p(1600, 0), p(1600, 300), p(2000, 300), p(2000, 0));
    let mixed_curve_conic =
        strict_new!(RationalQuadraticBezier; p(2400, 0), p(2600, 400), p(2800, 0), r(2)).unwrap();
    c.fallible(
        "line_mixed_curve_arrangement_exact_cell_graph",
        || {
            arrange_line_segments_with_mixed_curves(
                std::slice::from_ref(&mixed_curve_line),
                std::slice::from_ref(&mixed_curve_arc),
                std::slice::from_ref(&mixed_curve_quadratic),
                std::slice::from_ref(&mixed_curve_cubic),
                std::slice::from_ref(&mixed_curve_conic),
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph)
        },
        |v| roles(&v.loop_roles, 4, 0, 1),
    );

    let sweep_box_line = strict_segment!(p(0, 0), p(800, 0));
    let sweep_box_arc =
        strict_new!(ExplicitCircularArc; p(400, 0), r(400), p(0, 0), p(800, 0), ArcDirection::Cw)
            .unwrap();
    let sweep_box_quadratic = QuadraticBezier::new(p(200, -100), p(400, -300), p(600, -100));
    c.fallible(
        "line_mixed_curve_sweep_box_admission",
        || {
            arrange_line_segments_with_mixed_curves(
                std::slice::from_ref(&sweep_box_line),
                std::slice::from_ref(&sweep_box_arc),
                std::slice::from_ref(&sweep_box_quadratic),
                &[],
                &[],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.cell_graph)
        },
        |v| roles(&v.loop_roles, 1, 0, 1),
    );

    let bezier_extrema_box_line = strict_segment!(p(0, 0), p(400, 0));
    let bezier_extrema_box_quadratic = QuadraticBezier::new(p(0, 0), p(200, 200), p(400, 0));
    let bezier_extrema_box_cubic = CubicBezier::new(
        p(0, 200),
        pq(100, 1, 300, 2),
        pq(300, 1, 300, 2),
        p(400, 200),
    );
    c.fallible(
        "line_mixed_bezier_extrema_box_admission",
        || {
            arrange_line_segments_with_mixed_beziers(
                std::slice::from_ref(&bezier_extrema_box_line),
                std::slice::from_ref(&bezier_extrema_box_quadratic),
                std::slice::from_ref(&bezier_extrema_box_cubic),
                &[],
                PredicatePolicy::STRICT,
            )
            .map(|report| (report.fragment_envelopes, report.fragment_separations))
        },
        |v| {
            assert_eq!(v.1.len(), 1);
            assert_eq!(
                v.1[0].class,
                MixedCurveFragmentSeparationClass::LeftBelowRightY
            )
        },
    );

    let conic_extrema_box_conic =
        strict_new!(RationalQuadraticBezier; p(0, 200), p(200, 0), p(400, 200), rq(1, 3)).unwrap();
    c.fallible(
        "line_mixed_conic_extrema_box_admission",
        || {
            arrange_line_segments_with_mixed_beziers(
                std::slice::from_ref(&bezier_extrema_box_line),
                std::slice::from_ref(&bezier_extrema_box_quadratic),
                &[],
                std::slice::from_ref(&conic_extrema_box_conic),
                PredicatePolicy::STRICT,
            )
            .map(|report| (report.fragment_envelopes, report.fragment_separations))
        },
        |v| {
            assert_eq!(v.1.len(), 1);
            assert_eq!(
                v.1[0].class,
                MixedCurveFragmentSeparationClass::LeftBelowRightY
            )
        },
    );

    let mixed_evidence_line = strict_segment!(p(200, 0), p(600, 0));
    let mixed_evidence_cubic = CubicBezier::new(p(0, 0), p(100, 0), p(700, 0), p(800, 0));
    let mixed_evidence_conic =
        strict_new!(RationalQuadraticBezier; p(1000, 0), p(1800, 0), p(1000, 0), r(1)).unwrap();
    let mixed_evidence_conic_line = strict_segment!(p(1100, 0), p(1300, 0));
    c.fallible(
        "line_mixed_bezier_algebraic_evidence_retention",
        || {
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
        },
        |v| assert_eq!((v.0.len(), v.1.len(), v.2.len()), (8, 8, 6)),
    );

    let mixed_endpoint_contact_line = strict_segment!(p(0, 0), p(800, 0));
    let mixed_endpoint_contact_quadratic = QuadraticBezier::new(p(0, 0), p(200, 200), p(400, 0));
    let mixed_endpoint_contact_cubic =
        CubicBezier::new(p(400, 0), p(500, -100), p(700, -100), p(800, 0));
    c.fallible(
        "line_mixed_bezier_endpoint_contact_certificate",
        || {
            arrange_line_segments_with_mixed_beziers(
                std::slice::from_ref(&mixed_endpoint_contact_line),
                std::slice::from_ref(&mixed_endpoint_contact_quadratic),
                std::slice::from_ref(&mixed_endpoint_contact_cubic),
                &[],
                PredicatePolicy::STRICT,
            )
            .map(|report| report.fragment_separations)
        },
        |v| {
            assert_eq!(v.len(), 1);
            assert_eq!(
                v[0].class,
                MixedCurveFragmentSeparationClass::EndpointContact
            )
        },
    );
}

/// Check transverse and tangent contacts, overlap and exact promotion.
/// The last cubic has x = t and y = (t − 1/5)(t − 1/2)(t − 4/5).
/// Its three ordered crossings bound two cells against the x axis.
fn cubic_intersections(c: &mut impl Cases) {
    let line_cubic = CubicBezier::new(
        p(0, 0),
        pq(1000, 3, 500, 1),
        pq(2000, 3, 500, 1),
        p(1000, 0),
    );
    let line_cubic_line = strict_segment!(pq(0, 1, 375, 1), pq(1000, 1, 375, 1));
    c.case(
        "line_cubic_bezier_exact_events",
        || {
            intersect_axis_aligned_line_cubic_bezier(
                &line_cubic_line,
                &line_cubic,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.class, LineCubicBezierIntersectionClass::Tangent);
            assert_eq!(v.intersections.len(), 1)
        },
    );

    let line_cubic_diagonal_line = strict_segment!(p(0, 100), p(400, 300));
    c.case(
        "line_cubic_bezier_general_line_exact_events",
        || {
            intersect_line_cubic_bezier(
                &line_cubic_diagonal_line,
                &line_cubic,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.class, LineCubicBezierIntersectionClass::OnePoint);
            assert_eq!(v.intersections.len(), 1)
        },
    );
    c.fallible(
        "line_cubic_bezier_arrangement_cleanup",
        || {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_line),
                std::slice::from_ref(&line_cubic),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.events[0].class, LineCubicBezierIntersectionClass::Tangent);
            assert_eq!(v.cubic_fragments.len(), 2)
        },
    );

    let line_cubic_cell = CubicBezier::new(p(0, 0), p(0, 500), p(1000, 500), p(1000, 0));
    let line_cubic_cell_line = strict_segment!(p(0, 0), p(1000, 0));
    c.fallible(
        "line_cubic_bezier_exact_cell_graph",
        || {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_cell_line),
                std::slice::from_ref(&line_cubic_cell),
                PredicatePolicy::STRICT,
            )
        },
        |v| roles(&v.cell_graph.loop_roles, 1, 0, 1),
    );

    let line_cubic_overlap =
        CubicBezier::new(p(0, 0), pq(1000, 3, 0, 1), pq(2000, 3, 0, 1), p(1000, 0));
    let line_cubic_overlap_line = strict_segment!(p(250, 0), p(750, 0));
    c.fallible(
        "line_cubic_bezier_overlap_promotion",
        || {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_overlap_line),
                std::slice::from_ref(&line_cubic_overlap),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.events[0].class, LineCubicBezierIntersectionClass::Overlap);
            assert_eq!(v.cubic_fragments.len(), 3)
        },
    );

    let line_cubic_general_overlap =
        CubicBezier::new(p(0, 0), pq(8, 3, 8, 3), pq(16, 3, 16, 3), p(8, 8));
    let line_cubic_general_overlap_line = strict_segment!(p(2, 2), p(6, 6));
    c.fallible(
        "line_cubic_bezier_general_overlap_promotion",
        || {
            arrange_line_segments_with_cubic_beziers(
                std::slice::from_ref(&line_cubic_general_overlap_line),
                std::slice::from_ref(&line_cubic_general_overlap),
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.events[0].class, LineCubicBezierIntersectionClass::Overlap);
            assert_eq!(v.cubic_fragments.len(), 3)
        },
    );

    let line_cubic_exact_overlap = CubicBezier::new(p(0, 0), p(8, 0), p(8, 0), p(0, 0));
    let line_cubic_exact_overlap_line = strict_segment!(p(0, 0), pq(9, 2, 0, 1));

    for name in [
        "line_cubic_bezier_exact_algebraic_overlap_promotion",
        "line_cubic_bezier_exact_algebraic_overlap_extrema_envelopes",
    ] {
        c.fallible(
            name,
            || {
                arrange_line_segments_with_cubic_beziers(
                    std::slice::from_ref(&line_cubic_exact_overlap_line),
                    std::slice::from_ref(&line_cubic_exact_overlap),
                    PredicatePolicy::STRICT,
                )
            },
            |v| {
                use LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::{Ambiguous, Ordered};
                assert_eq!(v.exact_algebraic_overlap_breakpoint_promotions.len(), 4);
                let sequences = &v.algebraic_overlap_breakpoint_sequences;
                assert_eq!(sequences[0].class, Ordered);
                assert_eq!(sequences[1].class, Ambiguous);
                assert_eq!(sequences[1].blockers.len(), 2);
                assert_eq!(v.algebraic_overlap_endpoint_envelopes[2].x_upper, r(6))
            },
        );
    }

    let line_cubic_nonlinear_overlap = CubicBezier::new(p(0, 0), p(100, 0), p(700, 0), p(800, 0));
    let line_cubic_nonlinear_overlap_line = strict_segment!(p(200, 0), p(600, 0));
    c.case(
        "line_cubic_bezier_nonlinear_overlap_evidence",
        || {
            intersect_axis_aligned_line_cubic_bezier(
                &line_cubic_nonlinear_overlap_line,
                &line_cubic_nonlinear_overlap,
                PredicatePolicy::STRICT,
            )
        },
        |report| {
            let overlap = report.support_overlap.as_ref().expect("common support");
            assert_eq!(overlap.inverse_boundary_roots.len(), 2);
            for (boundary, x) in overlap.inverse_boundary_roots.iter().zip([200, 600]) {
                assert_eq!(boundary.value, r(x));
                assert_eq!(boundary.roots.len(), 3);
                assert_eq!(
                    boundary
                        .roots
                        .iter()
                        .filter(|root| root.parameter_domain
                            == LineCubicAlgebraicRootDomain::InsideUnitInterval)
                        .count(),
                    1
                );
            }
        },
    );

    for name in [
        "line_cubic_bezier_nonlinear_overlap_retention",
        "line_cubic_bezier_nonlinear_overlap_ordering",
        "line_cubic_bezier_nonlinear_overlap_envelopes",
    ] {
        c.fallible(
            name,
            || {
                arrange_line_segments_with_cubic_beziers(
                    std::slice::from_ref(&line_cubic_nonlinear_overlap_line),
                    std::slice::from_ref(&line_cubic_nonlinear_overlap),
                    PredicatePolicy::STRICT,
                )
            },
            |v| {
                assert_eq!(v.algebraic_overlap_breakpoints.len(), 6);
                assert_eq!(v.algebraic_overlap_breakpoint_orders.len(), 1);
                assert_eq!(v.algebraic_overlap_breakpoint_sequences.len(), 2);
                assert!(
                    v.algebraic_overlap_breakpoint_sequences
                        .iter()
                        .all(|s| s.class
                            == LineCubicBezierAlgebraicOverlapBreakpointSequenceClass::Ordered)
                );
                assert_eq!(v.algebraic_overlap_endpoint_envelopes.len(), 6);
                assert_eq!(v.algebraic_overlap_endpoint_envelopes[1].x_lower, r(200));
                assert_eq!(v.algebraic_overlap_endpoint_envelopes[1].x_upper, r(600))
            },
        );
    }

    let line_cubic_algebraic = CubicBezier::new(p(0, 0), pq(1, 3, 0, 1), pq(2, 3, 0, 1), p(1, 1));
    let line_cubic_algebraic_line = strict_segment!(pq(0, 1, 1, 8), pq(1, 1, 1, 8));
    let line_cubic_general_algebraic_line = strict_segment!(pq(0, 1, -3, 8), pq(1, 1, 5, 8));
    c.case(
        "line_cubic_bezier_algebraic_support_point_images",
        || {
            intersect_axis_aligned_line_cubic_bezier(
                &line_cubic_algebraic_line,
                &line_cubic_algebraic,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.algebraic_support_roots.len(), 1);
            assert_eq!(
                v.algebraic_support_roots
                    .iter()
                    .filter(|root| root.parameter_domain
                        == LineCubicAlgebraicRootDomain::InsideUnitInterval
                        && root.point_image.segment_domain
                            == LineCubicAlgebraicPointDomain::InsideSegmentBounds)
                    .count(),
                1
            )
        },
    );
    c.case(
        "line_cubic_bezier_general_algebraic_support_point_images",
        || {
            intersect_line_cubic_bezier(
                &line_cubic_general_algebraic_line,
                &line_cubic_algebraic,
                PredicatePolicy::STRICT,
            )
        },
        |v| {
            assert_eq!(v.algebraic_support_roots.len(), 3);
            assert_eq!(
                v.algebraic_support_roots
                    .iter()
                    .filter(|root| root.parameter_domain
                        == LineCubicAlgebraicRootDomain::InsideUnitInterval
                        && root.point_image.segment_domain
                            == LineCubicAlgebraicPointDomain::InsideSegmentBounds)
                    .count(),
                2
            )
        },
    );

    for name in [
        "line_cubic_bezier_algebraic_breakpoint_retention",
        "line_cubic_bezier_exact_algebraic_breakpoint_promotion",
    ] {
        c.fallible(
            name,
            || {
                arrange_line_segments_with_cubic_beziers(
                    std::slice::from_ref(&line_cubic_algebraic_line),
                    std::slice::from_ref(&line_cubic_algebraic),
                    PredicatePolicy::STRICT,
                )
            },
            |v| {
                assert_eq!(v.algebraic_breakpoints.len(), 1);
                assert_eq!(v.exact_algebraic_breakpoint_promotions.len(), 1);
                assert_eq!(
                    v.exact_algebraic_breakpoint_promotions[0].point,
                    pq(1, 2, 1, 8)
                );
                assert_eq!((v.line_fragments.len(), v.cubic_fragments.len()), (2, 2))
            },
        );
    }

    let line_cubic_three_root = CubicBezier::new(
        pq(0, 1, -2, 25),
        pq(1, 3, 7, 50),
        pq(2, 3, -7, 50),
        pq(1, 1, 2, 25),
    );
    let line_cubic_three_root_line = strict_segment!(p(0, 0), p(1, 0));

    for name in [
        "line_cubic_bezier_algebraic_order_evidence",
        "line_cubic_bezier_algebraic_sequence_readiness",
        "line_cubic_bezier_algebraic_source_spans",
        "line_cubic_bezier_algebraic_endpoint_envelopes",
        "line_cubic_bezier_algebraic_envelope_extrema_replay",
    ] {
        c.fallible(
            name,
            || {
                arrange_line_segments_with_cubic_beziers(
                    std::slice::from_ref(&line_cubic_three_root_line),
                    std::slice::from_ref(&line_cubic_three_root),
                    PredicatePolicy::STRICT,
                )
            },
            |v| {
                assert_eq!(v.algebraic_breakpoint_orders.len(), 3);
                use hyperpath::LineCubicBezierAlgebraicBreakpointOrderClass::Before;
                assert!(
                    v.algebraic_breakpoint_orders
                        .iter()
                        .all(|order| order.cubic_order == Some(Before)
                            && order.line_order == Some(Before))
                );
                assert_eq!(v.algebraic_breakpoint_sequences.len(), 2);
                assert!(
                    v.algebraic_breakpoint_sequences.iter().all(
                        |s| s.class == LineCubicBezierAlgebraicBreakpointSequenceClass::Ordered
                    )
                );
                assert_eq!(v.algebraic_source_spans.len(), 8);
                assert_eq!(v.algebraic_endpoint_envelopes.len(), 8);
                // Both inner spans have zero endpoint heights, yet each
                // contains a strict interior extremum of opposite sign.
                let envelopes = &v.algebraic_endpoint_envelopes;
                assert_eq!(
                    hyperlimit::compare_reals(
                        &envelopes[1].y_upper,
                        &r(0),
                        PredicatePolicy::STRICT
                    )
                    .value(),
                    Some(std::cmp::Ordering::Greater)
                );
                assert_eq!(
                    hyperlimit::compare_reals(
                        &envelopes[2].y_lower,
                        &r(0),
                        PredicatePolicy::STRICT
                    )
                    .value(),
                    Some(std::cmp::Ordering::Less)
                );
                let visits = &v.exact_algebraic_breakpoint_promotions;
                assert_eq!(visits.len(), 3);
                for (visit, t) in visits.iter().zip([rq(1, 5), rq(1, 2), rq(4, 5)]) {
                    assert_eq!(visit.cubic_parameter, t);
                    assert_eq!(visit.line_parameter, t);
                }
                roles(&v.cell_graph.loop_roles, 2, 0, 1)
            },
        );
    }
}
