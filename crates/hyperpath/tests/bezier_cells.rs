//! Analytic face integrals and contact witnesses for exact Bézier arrangements.

#[path = "support/routing_inputs.rs"]
mod routing_inputs;
use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    BezierParameter, CubicBezier, CurveArrangementCellFaceClass as Face, CurveArrangementCellGraph,
    LinePathSegment, LineQuadraticBezierIntersectionClass as Contact, QuadraticBezier,
    RationalQuadraticBezier, arrange_cubic_beziers, arrange_line_segments_with_quadratic_beziers,
    arrange_line_segments_with_rational_quadratic_beziers, arrange_quadratic_beziers,
    arrange_rational_quadratic_beziers, intersect_axis_aligned_line_quadratic_bezier,
    intersect_line_quadratic_bezier,
};
use hyperreal::Real;
use routing_inputs::{p, r, rq};
include!("../../hypersolve/tests/support/hidden_positive.rs");

/// Both public policies must retain proof of every topological decision.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512];

/// Check both walks independently, including the sign and the successor cycle.
fn check_faces(graph: &CurveArrangementCellGraph, twice: Real) {
    assert_eq!(graph.faces.len(), 2);
    for (class, area) in [(Face::Bounded, twice.clone()), (Face::Exterior, -twice)] {
        let face = graph.faces.iter().find(|face| face.class == class).unwrap();
        assert_eq!(face.signed_area_twice, area);
        assert!(!face.half_edges.is_empty());
        for (i, &edge) in face.half_edges.iter().enumerate() {
            let next = face.half_edges[(i + 1) % face.half_edges.len()];
            assert_eq!(graph.half_edges[edge].next, Some(next));
            assert_eq!(graph.half_edges[edge].to, graph.half_edges[next].from);
        }
    }
}

/// The height above the chord is 16t(1-t) and dx = 8 dt. Twice the
/// enclosed area is 128/3 in every translated frame and either direction.
#[test]
fn quadratic_chord_integrals_are_translation_invariant() {
    for policy in POLICIES {
        for (x, y) in [(7, 8), (-1, -8), (0, 0)] {
            for d in [1, -1] {
                let start = p(x, y);
                let control = p(x + 4 * d, y + 8);
                let end = p(x + 8 * d, y);
                let chord = LinePathSegment::new(end.clone(), start.clone(), policy).unwrap();
                let curve = QuadraticBezier::new(start, control, end);
                let report =
                    arrange_line_segments_with_quadratic_beziers(&[chord], &[curve], policy)
                        .unwrap();
                check_faces(&report.cell_graph, rq(128, 3));
            }
        }
    }
}

/// At unit weight the same parameterization has homogeneous denominator one.
#[test]
fn conic_chord_integrals_are_translation_invariant() {
    for policy in POLICIES {
        for (x, y) in [(7, 8), (-1, -8), (0, 0)] {
            for d in [1, -1] {
                let start = p(x, y);
                let control = p(x + 4 * d, y + 8);
                let end = p(x + 8 * d, y);
                let chord = LinePathSegment::new(end.clone(), start.clone(), policy).unwrap();
                let conic =
                    RationalQuadraticBezier::new(start, control, end, r(1), policy).unwrap();
                let report = arrange_line_segments_with_rational_quadratic_beziers(
                    &[chord],
                    &[conic],
                    policy,
                )
                .unwrap();
                check_faces(&report.cell_graph, rq(128, 3));
            }
        }
    }
}

/// Two translated parabolic caps give twice the area of a single cap.
/// Subdivide each at a different interior parameter and replay all fragments.
#[test]
fn split_lenses_retain_both_cap_integrals() {
    for policy in POLICIES {
        let events = [
            vec![BezierParameter::new(1, 3).unwrap()],
            vec![BezierParameter::new(3, 4).unwrap()],
        ];
        let controls = [(p(1, 9), p(5, 17), p(9, 9)), (p(9, 9), p(5, 1), p(1, 9))];
        let curves = controls
            .clone()
            .map(|(a, b, c)| QuadraticBezier::new(a, b, c));
        let conics =
            controls.map(|(a, b, c)| RationalQuadraticBezier::new(a, b, c, r(1), policy).unwrap());
        let report = arrange_quadratic_beziers(&curves, &events, policy).unwrap();
        check_faces(&report.cell_graph, rq(256, 3));
        let fragments = report
            .fragments
            .into_iter()
            .map(|f| f.curve)
            .collect::<Vec<_>>();
        check_faces(
            &arrange_quadratic_beziers(&fragments, &vec![vec![]; fragments.len()], policy)
                .unwrap()
                .cell_graph,
            rq(256, 3),
        );
        check_faces(
            &arrange_rational_quadratic_beziers(&conics, &events, policy)
                .unwrap()
                .cell_graph,
            rq(256, 3),
        );
    }
}

/// For a closed cubic with offsets u,v from its base point, the translated
/// integrand is 9 cross(u,v) t²(1-t)². Its integral is 3 cross(u,v)/10.
#[test]
fn closed_cubic_has_a_face_with_or_without_a_split() {
    for policy in POLICIES {
        for (a, b) in [(p(3, 4), p(2, 5)), (p(2, 5), p(3, 4))] {
            let curve = CubicBezier::new(p(2, 4), a, b, p(2, 4));
            for split in [vec![BezierParameter::new(1, 2).unwrap()], vec![]] {
                let parts = split.len() + 1;
                let report =
                    arrange_cubic_beziers(std::slice::from_ref(&curve), &[split], policy).unwrap();
                assert_eq!(report.cell_graph.edges.len(), parts);
                assert_eq!(report.cell_graph.vertices.len(), parts);
                check_faces(&report.cell_graph, rq(3, 10));
            }
        }
    }
}

/// A vanishing endpoint displacement does not entail a double root.
/// The two visits at 1/4 and 3/4 have the same point and opposite velocities.
#[test]
fn one_line_point_retains_both_quadratic_parameters() {
    for policy in POLICIES {
        let line = LinePathSegment::new(p(0, 1), p(2, 1), policy).unwrap();
        let curve = QuadraticBezier::new(p(1, 4), p(1, -4), p(1, 4));
        let report =
            arrange_line_segments_with_quadratic_beziers(&[line], &[curve], policy).unwrap();
        let event = &report.events[0];
        assert_eq!(event.class, Contact::OnePoint);
        assert_eq!(event.intersection.intersections.len(), 2);
        for (witness, t) in event
            .intersection
            .intersections
            .iter()
            .zip([rq(1, 4), rq(3, 4)])
        {
            assert_eq!(witness.parameter, t);
            assert_eq!(witness.point, p(1, 1));
        }
        assert_eq!(report.line_breakpoints[0].len(), 3);
        assert_eq!(report.bezier_breakpoints[0].len(), 4);
        assert_eq!(report.bezier_fragments.len(), 3);
    }
}

/// Positive height at the middle control rules out a collinear overlap.
/// The two endpoints still touch. An unresolved degree must stay unknown.
#[test]
fn an_unresolved_quadratic_never_proves_axis_overlap() {
    for policy in POLICIES {
        let line = LinePathSegment::new(p(0, 0), p(2, 0), policy).unwrap();
        let curve = QuadraticBezier::new(p(0, 0), Point2::new(r(1), hidden_positive()), p(2, 0));
        for predicate in [
            intersect_line_quadratic_bezier,
            intersect_axis_aligned_line_quadratic_bezier,
        ] {
            assert_eq!(predicate(&line, &curve, policy).class, Contact::Unknown);
        }
        let report =
            arrange_line_segments_with_quadratic_beziers(&[line], &[curve], policy).unwrap();
        assert_eq!(report.events[0].class, Contact::Unknown);
        assert!(report.cell_graph.edges.is_empty());
    }
}

/// The exact minimum lies below the line by 2⁻²⁰⁴⁹. A failed discriminant
/// decision cannot be replaced with disjointness from the endpoints.
#[test]
fn an_unresolved_discriminant_never_proves_axis_separation() {
    for policy in POLICIES {
        let line = LinePathSegment::new(p(0, 0), p(2, 0), policy).unwrap();
        let curve = QuadraticBezier::new(
            p(0, 1),
            Point2::new(r(1), -r(1) - hidden_positive()),
            p(2, 1),
        );
        assert_eq!(
            intersect_line_quadratic_bezier(&line, &curve, policy).class,
            Contact::Unknown
        );
    }
}

/// Degree elevation and unit weights preserve the retraced quadratic.
/// The line still has one split point while the curve has two visits.
#[test]
fn both_visits_survive_degree_elevation_and_unit_weights() {
    use hyperpath::{
        LineCubicBezierIntersectionClass, LineRationalQuadraticBezierIntersectionClass,
        arrange_line_segments_with_cubic_beziers,
        arrange_line_segments_with_rational_quadratic_beziers,
    };
    for policy in POLICIES {
        let line = LinePathSegment::new(p(0, 3), p(2, 3), policy).unwrap();
        let cubic = CubicBezier::new(p(1, 12), p(1, -4), p(1, -4), p(1, 12));
        let conic =
            RationalQuadraticBezier::new(p(1, 12), p(1, -12), p(1, 12), r(1), policy).unwrap();
        let c =
            arrange_line_segments_with_cubic_beziers(std::slice::from_ref(&line), &[cubic], policy)
                .unwrap();
        let w = arrange_line_segments_with_rational_quadratic_beziers(&[line], &[conic], policy)
            .unwrap();
        assert_eq!(
            c.events[0].class,
            LineCubicBezierIntersectionClass::OnePoint
        );
        assert_eq!(
            w.events[0].class,
            LineRationalQuadraticBezierIntersectionClass::OnePoint
        );
        assert_eq!(c.events[0].intersection.intersections.len(), 2);
        assert_eq!(w.events[0].intersection.intersections.len(), 2);
        assert_eq!(c.cubic_breakpoints[0].len(), 4);
        assert_eq!(w.conic_breakpoints[0].len(), 4);
        for (i, t) in [rq(1, 4), rq(3, 4)].iter().enumerate() {
            assert_eq!(c.events[0].intersection.intersections[i].parameter, *t);
            assert_eq!(w.events[0].intersection.intersections[i].parameter, *t);
        }
    }
}

/// At height 2⁻²⁰⁴⁸ the translated supports are distinct. A terminal
/// approximation cannot supply a certified split or overlap witness.
#[test]
fn permissive_policy_cannot_turn_a_hidden_gap_into_contact() {
    use hyperpath::{
        LineCubicBezierIntersectionClass, LineRationalQuadraticBezierIntersectionClass,
        intersect_line_cubic_bezier, intersect_line_rational_quadratic_bezier,
    };
    for policy in POLICIES {
        let line = LinePathSegment::new(p(0, 0), p(6, 0), policy).unwrap();
        let y = hidden_positive();
        let above = |x| Point2::new(r(x), y.clone());
        let q = QuadraticBezier::new(above(0), above(3), above(6));
        let c = CubicBezier::new(above(0), above(2), above(4), above(6));
        let w = RationalQuadraticBezier::new(above(0), above(3), above(6), r(1), policy).unwrap();
        assert_eq!(
            intersect_line_quadratic_bezier(&line, &q, policy).class,
            Contact::Unknown
        );
        assert_eq!(
            intersect_line_cubic_bezier(&line, &c, policy).class,
            LineCubicBezierIntersectionClass::Unknown
        );
        assert_eq!(
            intersect_line_rational_quadratic_bezier(&line, &w, policy).class,
            LineRationalQuadraticBezierIntersectionClass::Unknown
        );
    }
}

/// A quadratic retracing its support is already unresolved in the pair
/// scheduler. The mixed scheduler must preserve that graph exclusion.
#[test]
fn mixed_topology_respects_unresolved_quadratic_incidence() {
    use hyperpath::arrange_line_segments_with_mixed_beziers;
    for policy in POLICIES {
        let line = LinePathSegment::new(p(1, 1), p(3, 3), policy).unwrap();
        let q = QuadraticBezier::new(p(0, 0), p(4, 4), p(0, 0));
        let report =
            arrange_line_segments_with_mixed_beziers(&[line], &[q], &[], &[], policy).unwrap();
        assert_eq!(report.quadratic_events[0].class, Contact::Unknown);
        assert!(report.cell_graph.edges.is_empty());
        assert_eq!(report.line_fragments.len(), 1);
        assert_eq!(report.quadratic_fragments.len(), 1);
    }
}

#[path = "support/bezier_inputs.rs"]
mod bezier_inputs;

/// Keep the original collapsed fixture and the exact bytes that exposed
/// lost loops, coincident conic endpoints and third-order departure.
#[test]
fn replay_bezier_arrangement_seeds() {
    for input in [
        &include_bytes!("../fuzz/seeds/bezier_arrangement/collapsed_line_and_conic")[..],
        include_bytes!("../fuzz/seeds/bezier_arrangement/closed_cubic"),
        include_bytes!("../fuzz/seeds/bezier_arrangement/cubic_prefix_loop"),
        include_bytes!("../fuzz/seeds/bezier_arrangement/conic_returns_to_start"),
        include_bytes!("../fuzz/seeds/bezier_arrangement/stationary_cubic"),
    ] {
        bezier_inputs::check(input);
    }
}

/// The inner cap reaches y = 3. The outer loop's first interior candidate
/// at y = 2 lies inside it. A smaller loop cannot contain its parent.
/// A second fixture places the candidate on the child's boundary.
#[test]
fn large_nested_children_cannot_reverse_containment() {
    use hyperpath::CurveArrangementLoopRoleClass as Role;
    for policy in POLICIES {
        for h in [6, 4] {
            let mut curves = [
                QuadraticBezier::new(p(-4, 0), p(0, 8), p(4, 0)),
                QuadraticBezier::new(p(4, 0), p(0, -8), p(-4, 0)),
                QuadraticBezier::new(p(-3, 0), p(0, h), p(3, 0)),
                QuadraticBezier::new(p(3, 0), p(0, -h), p(-3, 0)),
            ];
            for _ in 0..2 {
                let report =
                    arrange_quadratic_beziers(&curves, &[vec![], vec![], vec![], vec![]], policy)
                        .unwrap();
                let graph = report.cell_graph;
                assert_eq!(graph.faces.len(), 4);
                let outer = graph
                    .faces
                    .iter()
                    .position(|face| face.signed_area_twice == rq(256, 3))
                    .unwrap();
                let inner = graph
                    .faces
                    .iter()
                    .position(|face| face.signed_area_twice == r(8 * h))
                    .unwrap();
                let parent = &graph.loop_roles[outer];
                assert_eq!(parent.class, Role::Material);
                assert_eq!(parent.containment_depth, Some(0));
                assert!(parent.containers.is_empty());
                let child = &graph.loop_roles[inner];
                assert_eq!(child.class, Role::Hole);
                assert_eq!(child.containment_depth, Some(1));
                assert_eq!(child.containers, [outer]);
                curves.rotate_left(2);
            }
        }
    }
}

/// Strict convexity places the cap between the triangle through the
/// midpoint (height 8w/(1+w)) and the control triangle (height 8).
/// The two weights exercise the atan and log antiderivatives.
#[test]
fn weighted_caps_respect_both_triangle_bounds() {
    use hyperlimit::compare_reals;
    use std::cmp::Ordering;
    for policy in POLICIES {
        for (weight, lower) in [(rq(1, 2), rq(64, 3)), (r(2), rq(128, 3))] {
            let curve =
                RationalQuadraticBezier::new(p(0, 8), p(4, 16), p(8, 8), weight, policy).unwrap();
            let line = LinePathSegment::new(p(0, 8), p(8, 8), policy).unwrap();
            let report =
                arrange_line_segments_with_rational_quadratic_beziers(&[line], &[curve], policy)
                    .unwrap();
            assert_eq!(report.cell_graph.faces.len(), 2);
            for face in report.cell_graph.faces {
                let area = if face.class == Face::Bounded {
                    face.signed_area_twice
                } else {
                    -face.signed_area_twice
                };
                assert_eq!(
                    compare_reals(&area, &lower, PredicatePolicy::STRICT).value(),
                    Some(Ordering::Greater)
                );
                assert_eq!(
                    compare_reals(&area, &r(64), PredicatePolicy::STRICT).value(),
                    Some(Ordering::Less)
                );
            }
        }
    }
}

/// Move the split through all nine tenths of a closed cubic, a reversed
/// prefix loop, a stationary inflection and a retracing conic. The input
/// checker derives each expected edge count and integral in integer data.
#[test]
fn sweep_split_visits_in_both_directions() {
    for seed in [
        include_bytes!("../fuzz/seeds/bezier_arrangement/closed_cubic"),
        include_bytes!("../fuzz/seeds/bezier_arrangement/cubic_prefix_loop"),
        include_bytes!("../fuzz/seeds/bezier_arrangement/conic_returns_to_start"),
        include_bytes!("../fuzz/seeds/bezier_arrangement/stationary_cubic"),
    ] {
        for split in 0..9 {
            let mut input = *seed;
            input[0] = split;
            bezier_inputs::check(&input);
            for (a, b) in [(1, 5), (7, 9), (12, 16)] {
                input.swap(a, b);
                input.swap(a + 1, b + 1);
            }
            bezier_inputs::check(&input);
        }
    }
}
