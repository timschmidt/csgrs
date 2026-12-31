//! Segment construction, line and arc cells and tangent replay.

use super::{Cases, p, r, roles};
use criterion::black_box;
use hyperlimit::PredicatePolicy;
use hyperpath::{
    ArcDirection, CubicBezier, ExplicitCircularArc, LineArrangementCellFaceClass,
    RationalQuadraticBezier, TangentAlignment, TangentJoinClass, TangentSpan,
    arrange_explicit_arcs, arrange_line_segments, arrange_line_segments_with_explicit_arcs,
    certify_g1_chain, certify_g1_join_candidate, certify_tangent_alignment_candidate,
    classify_tangent_alignment, classify_tangent_chain, classify_tangent_join, g1_join_problem,
    oriented_tangent_alignment_problem, tangent_alignment_problem,
};

/// Check closed contacts, positive-area faces and oriented joins. A square
/// cut by one diagonal has two equal triangles of doubled area one million.
pub(super) fn register(c: &mut impl Cases) {
    let segment_start = p(0, 0);
    let segment_end = p(1000, 250);
    c.case(
        "line_segment_exact_construction",
        || {
            strict_segment!(
                black_box(segment_start.clone()),
                black_box(segment_end.clone()),
            )
        },
        |v| {
            assert_eq!((v.start(), v.end()), (&p(0, 0), &p(1000, 250)));
            assert_eq!(v.facts().endpoint_order, [std::cmp::Ordering::Less; 2]);
            assert_eq!((v.bounds_min(), v.bounds_max()), (v.start(), v.end()));
        },
    );

    let tangent_segment = strict_segment!(p(0, 0), p(1000, 250));
    c.case(
        "line_segment_exact_tangent",
        || tangent_segment.start_tangent(),
        |v| assert_eq!(*v, p(1000, 250)),
    );
    c.case(
        "tangent_alignment_exact_predicate",
        || classify_tangent_alignment(&p(3, 4), &p(6, 8), PredicatePolicy::STRICT),
        |v| assert_eq!(*v, TangentAlignment::SameDirection),
    );
    c.case(
        "tangent_join_exact_predicate",
        || {
            classify_tangent_join(
                &p(10, 20),
                &p(3, 4),
                &p(10, 20),
                &p(6, 8),
                PredicatePolicy::STRICT,
            )
        },
        |v| assert_eq!(v.class, TangentJoinClass::G1Continuous),
    );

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
    c.case(
        "tangent_chain_exact_predicate",
        || classify_tangent_chain(&tangent_chain, PredicatePolicy::STRICT),
        |v| {
            assert_eq!(v.joins.len(), 1);
            assert!(v.all_g1_continuous())
        },
    );
    c.case(
        "g1_chain_hypersolve_certification",
        || certify_g1_chain(&tangent_chain),
        |v| {
            assert_eq!(v.joins.len(), 1);
            assert!(v.all_certified())
        },
    );

    let line_arrangement_segments = vec![
        strict_segment!(p(0, 0), p(1000, 0)),
        strict_segment!(p(500, -250), p(500, 250)),
        strict_segment!(p(250, 0), p(750, 0)),
        strict_segment!(p(1000, 0), p(1200, 200)),
    ];
    c.fallible(
        "line_arrangement_exact_cleanup",
        || arrange_line_segments(&line_arrangement_segments, PredicatePolicy::STRICT),
        |v| {
            use hyperlimit::SegmentIntersection::*;
            assert_eq!(
                v.events.iter().map(|event| event.class).collect::<Vec<_>>(),
                [
                    Proper,
                    CollinearOverlap,
                    EndpointTouch,
                    Proper,
                    Disjoint,
                    Disjoint
                ]
            );
            assert_eq!(v.fragments.len(), 9);
            assert_eq!(v.cell_graph.edges.len(), 7);
            assert!(v.cell_graph.faces.is_empty())
        },
    );

    let line_cell_square = vec![
        strict_segment!(p(0, 0), p(1000, 0)),
        strict_segment!(p(1000, 0), p(1000, 1000)),
        strict_segment!(p(1000, 1000), p(0, 1000)),
        strict_segment!(p(0, 1000), p(0, 0)),
        strict_segment!(p(0, 0), p(1000, 1000)),
    ];
    c.fallible(
        "line_arrangement_exact_cell_graph",
        || arrange_line_segments(&line_cell_square, PredicatePolicy::STRICT),
        |v| {
            let graph = &v.cell_graph;
            assert_eq!(graph.edges.len(), 5);
            assert_eq!(graph.faces.len(), 3);
            assert_eq!(
                graph
                    .faces
                    .iter()
                    .filter(|face| face.class == LineArrangementCellFaceClass::Bounded
                        && face.signed_area_twice == r(1_000_000))
                    .count(),
                2
            )
        },
    );

    let line_arc_lines = vec![
        strict_segment!(p(-600, 0), p(600, 0)),
        strict_segment!(p(0, -600), p(0, 600)),
        strict_segment!(p(-500, 500), p(500, 500)),
    ];
    let line_arc_arcs = vec![
        strict_new!(ExplicitCircularArc; p(0, 0), r(500), p(500, 0), p(500, 0), ArcDirection::Ccw)
            .unwrap(),
    ];
    c.fallible(
        "line_arc_arrangement_axis_cleanup",
        || {
            arrange_line_segments_with_explicit_arcs(
                &line_arc_lines,
                &line_arc_arcs,
                PredicatePolicy::STRICT,
            )
        },
        |v| roles(&v.cell_graph.loop_roles, 4, 0, 1),
    );

    let line_arc_general_lines = vec![strict_segment!(p(-600, -800), p(600, 800))];
    c.fallible(
        "line_arc_arrangement_general_line_cleanup",
        || {
            arrange_line_segments_with_explicit_arcs(
                &line_arc_general_lines,
                &line_arc_arcs,
                PredicatePolicy::STRICT,
            )
        },
        |v| roles(&v.cell_graph.loop_roles, 2, 0, 1),
    );

    let line_arc_cell_lines = vec![strict_segment!(p(-500, 0), p(500, 0))];
    let line_arc_cell_arcs = vec![
        strict_new!(ExplicitCircularArc; p(0, 0), r(500), p(500, 0), p(-500, 0), ArcDirection::Ccw)
            .unwrap(),
    ];
    c.fallible(
        "line_arc_arrangement_exact_cell_graph",
        || {
            arrange_line_segments_with_explicit_arcs(
                &line_arc_cell_lines,
                &line_arc_cell_arcs,
                PredicatePolicy::STRICT,
            )
        },
        |v| roles(&v.cell_graph.loop_roles, 1, 0, 1),
    );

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
    c.fallible(
        "explicit_arc_arrangement_split_cleanup",
        || arrange_explicit_arcs(&arc_arrangement_arcs, PredicatePolicy::STRICT),
        |v| roles(&v.cell_graph.loop_roles, 2, 0, 1),
    );

    let arc_cell_arcs = vec![
        strict_new!(ExplicitCircularArc; p(0, 0), r(500), p(500, 0), p(-500, 0), ArcDirection::Ccw)
            .unwrap(),
        strict_new!(ExplicitCircularArc; p(0, 0), r(500), p(-500, 0), p(500, 0), ArcDirection::Ccw)
            .unwrap(),
    ];
    c.fallible(
        "explicit_arc_arrangement_exact_cell_graph",
        || arrange_explicit_arcs(&arc_cell_arcs, PredicatePolicy::STRICT),
        |v| roles(&v.cell_graph.loop_roles, 1, 0, 1),
    );

    let tangent_span_arc =
        strict_new!(ExplicitCircularArc; p(0, 0), r(5), p(3, 4), p(-3, 4), ArcDirection::Ccw)
            .unwrap();
    let tangent_span_curve = CubicBezier::new(p(-3, 4), p(-7, 1), p(-9, 1), p(-13, 4));
    let tangent_span_conic =
        strict_new!(RationalQuadraticBezier; p(0, 0), p(2, 4), p(4, 0), r(2)).unwrap();
    c.case(
        "tangent_span_from_exact_primitives",
        || {
            (
                TangentSpan::from_line_segment(&tangent_segment),
                TangentSpan::from_explicit_arc(&tangent_span_arc),
                TangentSpan::from_cubic_bezier(&tangent_span_curve),
                TangentSpan::from_rational_quadratic_bezier(&tangent_span_conic),
            )
        },
        |v| {
            assert_eq!(v.0.start_tangent, p(1000, 250));
            assert_eq!(v.1.end_tangent, p(-4, -3));
            assert_eq!(v.2.start_tangent, p(-12, -9));
            assert_eq!(v.3.as_ref().expect("conic tangent").end_tangent, p(8, -16))
        },
    );

    let tangent_candidate = p(3, 4);
    let tangent_target = p(6, 8);
    c.case(
        "tangent_alignment_problem_construction",
        || {
            tangent_alignment_problem(
                black_box(tangent_candidate.clone()),
                black_box(tangent_target.clone()),
            )
        },
        |v| assert!(certify_tangent_alignment_candidate(v).all_satisfied()),
    );

    let tangent_model =
        tangent_alignment_problem(tangent_candidate.clone(), tangent_target.clone());
    c.case(
        "tangent_alignment_hypersolve_certification",
        || certify_tangent_alignment_candidate(&tangent_model),
        |v| {
            assert_eq!(v.rows.len(), 1);
            assert!(v.all_satisfied())
        },
    );

    let oriented_tangent_model = oriented_tangent_alignment_problem(p(3, 4), p(6, 8));
    c.case(
        "oriented_tangent_alignment_hypersolve_certification",
        || certify_tangent_alignment_candidate(&oriented_tangent_model),
        |v| {
            assert_eq!(v.rows.len(), 2);
            assert!(v.all_satisfied())
        },
    );

    let g1_join_model = g1_join_problem(p(10, 20), p(3, 4), p(10, 20), p(6, 8));
    c.case(
        "g1_join_hypersolve_certification",
        || certify_g1_join_candidate(&g1_join_model),
        |v| {
            assert_eq!(v.rows.len(), 4);
            assert!(v.all_satisfied())
        },
    );
}
