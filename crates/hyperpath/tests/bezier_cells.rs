//! Analytic witnesses for exact Bézier arrangements. Check which
//! parameter visits survive restriction, how outgoing branches order
//! the face walks and when incomplete incidence, area or containment
//! proofs must prevent a topology decision.

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
#[path = "support/routing_inputs.rs"]
mod routing_inputs;
use fixture_order::real_order;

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

/// The height above the chord is 16t(1−t) and |dx/dt| = 8. Twice the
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

/// At unit weight the denominator is one. Translating or reflecting
/// the arch preserves its two directed walks with doubled areas ±128/3.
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
/// Split at different interior parameters. The conic restrictions must
/// have unit weights and match the polynomial controls before replay.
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
        let report = arrange_rational_quadratic_beziers(&conics, &events, policy).unwrap();
        check_faces(&report.cell_graph, rq(256, 3));
        assert_eq!(report.fragments.len(), 4);
        assert_eq!(report.fragments.len(), fragments.len());
        let mut replay = Vec::new();
        for (span, quadratic) in report.fragments.into_iter().zip(fragments) {
            let [a, b, c] = [span.start_control, span.control, span.end_control].map(|h| {
                assert_eq!(h.w, r(1));
                Point2::new(h.x, h.y)
            });
            assert_eq!(
                [&a, &b, &c],
                [quadratic.start(), quadratic.control(), quadratic.end()]
            );
            replay.push(RationalQuadraticBezier::new(a, b, c, r(1), policy).unwrap());
        }
        let replayed =
            arrange_rational_quadratic_beziers(&replay, &vec![vec![]; replay.len()], policy)
                .unwrap();
        check_faces(&replayed.cell_graph, rq(256, 3));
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

/// Close (3t, 2t³) with its chord. The lens around (x / 10⁸, 1)
/// stays within 10⁻⁸ on each axis by the convex hull property.
fn cubic_ray_lens(x: i64) -> [CubicBezier; 4] {
    let q =
        |dx: i64, dy: i64| Point2::new(rq(x + dx, 100_000_000), rq(100_000_000 + dy, 100_000_000));
    [
        CubicBezier::new(p(0, 0), p(1, 0), p(2, 0), p(3, 2)),
        CubicBezier::new(
            p(3, 2),
            Point2::new(r(2), rq(4, 3)),
            Point2::new(r(1), rq(2, 3)),
            p(0, 0),
        ),
        CubicBezier::new(q(-1, 0), q(-1, 1), q(1, 1), q(1, 0)),
        CubicBezier::new(q(1, 0), q(1, -1), q(-1, -1), q(-1, 0)),
    ]
}

/// Bound the whole lens against the increasing graph y = 2x³/27
/// and the chord y = 2x/3. Neither placement can touch either edge.
#[test]
fn cubic_ray_lens_nesting() {
    use hyperpath::CurveArrangementLoopRoleClass as Role;
    let scale = 100_000_000_i128;
    for (x, inside) in [(238_110_000, true), (238_111_000, false)] {
        let mut curves = cubic_ray_lens(x);
        let x = i128::from(x);
        assert!(3 * (scale + 1) < 2 * (x - 1));
        if inside {
            assert!(2 * (x + 1).pow(3) < 27 * (scale - 1) * scale.pow(2));
        } else {
            assert!(2 * (x - 1).pow(3) > 27 * (scale + 1) * scale.pow(2));
        }
        for policy in POLICIES {
            for _ in 0..2 {
                let graph =
                    arrange_cubic_beziers(&curves, &[vec![], vec![], vec![], vec![]], policy)
                        .unwrap()
                        .cell_graph;
                assert_eq!(graph.faces.len(), 4);
                let outer = graph
                    .faces
                    .iter()
                    .position(|f| f.signed_area_twice == r(3))
                    .unwrap();
                let bounded = graph
                    .loop_roles
                    .iter()
                    .filter(|role| graph.faces[role.face].class == Face::Bounded);
                let mut count = 0;
                for role in bounded {
                    count += 1;
                    let hole = inside && role.face != outer;
                    assert_eq!(role.blocker, None);
                    assert!(role.representative.is_some());
                    assert_eq!(role.class, if hole { Role::Hole } else { Role::Material });
                    assert_eq!(role.containment_depth, Some(usize::from(hole)));
                    assert_eq!(role.containers, if hole { vec![outer] } else { vec![] });
                }
                assert_eq!(count, 2);
                curves.rotate_left(2);
            }
        }
    }
}

/// With the lens well inside the cap, all ray enclosures already
/// separate. Pin scalar construction counts on this completed schedule.
#[cfg(feature = "dispatch-trace")]
#[test]
fn cubic_ray_lens_separated_dispatch() {
    use hyperreal::dispatch_trace;
    let curves = cubic_ray_lens(200_000_000);
    let splits = [vec![], vec![], vec![], vec![]];
    for policy in POLICIES {
        let run = || arrange_cubic_beziers(&curves, &splits, policy).unwrap();
        let expected = run();
        dispatch_trace::reset();
        let actual = dispatch_trace::with_recording(run);
        let trace = dispatch_trace::take_trace();
        assert_eq!(actual, expected);
        assert_eq!(trace.path_count("real", "constructor", "zero"), 912);
        assert_eq!(trace.path_count("real", "constructor", "one"), 86);
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }
}

/// A denied interior probe and a denied container test retain the
/// solver refusal. An isolated walk needs no probe to prove depth zero.
#[test]
fn cubic_ray_lens_refusal_and_retry() {
    use hyperpath::{
        CurveArrangementLoopRoleBlocker as Blocker, CurveArrangementLoopRoleClass as Role,
    };
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let curves = cubic_ray_lens(200_000_000);
    let splits = [vec![], vec![], vec![], vec![]];
    for policy in POLICIES {
        for n in [4, 2] {
            let run = || {
                arrange_cubic_beziers(&curves[..n], &splits[..n], policy)
                    .unwrap()
                    .cell_graph
            };
            for (budget, kind) in [
                (WorkBudget::ZERO, WorkKind::RootRefinement),
                (
                    WorkBudget {
                        refinements: usize::MAX,
                        promotions: 0,
                    },
                    WorkKind::AlgebraicPromotion,
                ),
                (WorkBudget::UNLIMITED, WorkKind::Cancellation),
            ] {
                let token = CancellationToken::new();
                if kind == WorkKind::Cancellation {
                    token.cancel();
                }
                let denied = with_cancellable_budget(budget, &token, || {
                    let graph = run();
                    let mut count = 0;
                    for role in graph
                        .loop_roles
                        .iter()
                        .filter(|role| role.class != Role::Exterior)
                    {
                        count += 1;
                        assert_eq!(role.blocker, Some(Blocker::BudgetExhausted));
                        assert!(role.containers.is_empty());
                        if n == 2 {
                            assert_eq!(role.class, Role::Material);
                            assert_eq!(role.containment_depth, Some(0));
                            assert!(role.representative.is_none());
                        } else {
                            assert_eq!(role.class, Role::Uncertain);
                            assert_eq!(role.containment_depth, None);
                            assert_eq!(
                                role.representative.is_some(),
                                graph.faces[role.face].signed_area_twice != r(3)
                            );
                        }
                    }
                    assert_eq!(count, n / 2);
                });
                assert_eq!(denied.result.unwrap_err().kind(), kind);
                let retry = run();
                assert!(retry.loop_roles.iter().all(|r| r.blocker.is_none()));
                assert_eq!(
                    retry
                        .loop_roles
                        .iter()
                        .filter(|r| r.class == Role::Hole)
                        .count(),
                    usize::from(n == 4)
                );
                assert_eq!(
                    retry
                        .loop_roles
                        .iter()
                        .filter(|r| r.class == Role::Material && r.representative.is_some())
                        .count(),
                    1
                );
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

/// For x=16t(1−t), x=−5 has roots −1/4 and 5/4. Only the two
/// visits to x=3 may partition the source. Reversal changes candidate
/// indices and the line parameter, while the conic itinerary is fixed.
#[test]
fn conic_overlap_sequences_exclude_extrapolated_roots() {
    use hyperpath::LineRationalQuadraticBezierAlgebraicBreakpointDomain as Domain;
    for policy in POLICIES {
        for (a, b) in [(-5, 3), (3, -5), (-5, -12)] {
            let conics =
                [RationalQuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0), r(1), policy).unwrap()];
            let lines = [LinePathSegment::new(p(a, 0), p(b, 0), policy).unwrap()];
            let report =
                arrange_line_segments_with_rational_quadratic_beziers(&lines, &conics, policy)
                    .unwrap();
            let mixed = hyperpath::arrange_line_segments_with_mixed_beziers(
                &lines,
                &[],
                &[],
                &conics,
                policy,
            )
            .unwrap();
            let copied = &mixed.rational_quadratic_algebraic_evidence;
            assert_eq!(copied.algebraic_breakpoints, report.algebraic_breakpoints);
            assert_eq!(
                copied.algebraic_breakpoint_sequences,
                report.algebraic_breakpoint_sequences
            );
            assert_eq!(copied.algebraic_source_spans, report.algebraic_source_spans);
            assert_eq!(
                copied.algebraic_endpoint_envelopes,
                report.algebraic_endpoint_envelopes
            );
            assert_eq!(report.algebraic_breakpoints.len(), 4);
            for root in &report.algebraic_breakpoints {
                assert_eq!(
                    root.domain,
                    if root.boundary_value == r(3) {
                        Domain::InsideLineAndCurve
                    } else {
                        Domain::OutsideConic
                    }
                );
            }
            if b == -12 {
                assert!(report.algebraic_breakpoint_sequences.is_empty());
                assert!(report.algebraic_source_spans.is_empty());
                assert!(report.algebraic_endpoint_envelopes.is_empty());
                assert!(report.exact_algebraic_breakpoint_promotions.is_empty());
                continue;
            }
            assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
            for sequence in &report.algebraic_breakpoint_sequences {
                assert_eq!(
                    sequence.breakpoints,
                    if a == 3 { vec![0, 1] } else { vec![2, 3] }
                );
            }
            assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 2);
            assert_eq!(report.algebraic_source_spans.len(), 3);
            assert_eq!(report.algebraic_endpoint_envelopes.len(), 3);
            for (i, (lo, hi, min, max)) in [(0, 1, 0, 3), (1, 3, 3, 4), (3, 4, 0, 3)]
                .into_iter()
                .enumerate()
            {
                let span = &report.algebraic_source_spans[i];
                assert_eq!(span.parameter_lower, rq(lo, 4));
                assert_eq!(span.parameter_upper, rq(hi, 4));
                let bounds = &report.algebraic_endpoint_envelopes[i];
                assert_eq!(bounds.span, i);
                assert_eq!(bounds.x_lower, r(min));
                assert_eq!(bounds.x_upper, r(max));
            }
        }
    }
}

/// At a shared corner a zero derivative still has a one-sided direction.
/// The quadratic leaves southwest. The cubic leaves north at second
/// order or east at third order, giving opposite cross-product signs.
#[test]
fn stationary_mixed_corners_follow_the_first_nonzero_difference() {
    use hyperpath::{
        MixedCurveEndpointTangentClass as Turn, arrange_line_segments_with_mixed_beziers,
    };
    for policy in POLICIES {
        for reverse in [false, true] {
            let q = if reverse {
                QuadraticBezier::new(p(0, 0), p(0, 0), p(-1, -1))
            } else {
                QuadraticBezier::new(p(-1, -1), p(0, 0), p(0, 0))
            };
            for (second, end, turn) in [
                (p(0, 1), p(2, 1), Turn::Clockwise),
                (p(0, 0), p(2, 0), Turn::CounterClockwise),
            ] {
                let c = if reverse {
                    CubicBezier::new(end, second, p(0, 0), p(0, 0))
                } else {
                    CubicBezier::new(p(0, 0), p(0, 0), second, end)
                };
                let mixed = arrange_line_segments_with_mixed_beziers(
                    &[],
                    std::slice::from_ref(&q),
                    &[c],
                    &[],
                    policy,
                )
                .unwrap();
                assert_eq!(
                    mixed.fragment_separations[0].endpoint_tangent_class,
                    Some(turn)
                );
                assert_eq!(mixed.cell_graph.edges.len(), 2);
            }
            let (a, b) = if reverse {
                (p(0, 2), p(0, 0))
            } else {
                (p(0, 0), p(0, 2))
            };
            let conic = RationalQuadraticBezier::new(a, p(80, -7), b, r(0), policy).unwrap();
            let mixed = arrange_line_segments_with_mixed_beziers(
                &[],
                std::slice::from_ref(&q),
                &[],
                &[conic],
                policy,
            )
            .unwrap();
            assert_eq!(
                mixed.fragment_separations[0].endpoint_tangent_class,
                Some(Turn::Clockwise)
            );
            assert_eq!(mixed.cell_graph.edges.len(), 2);
            let point = CubicBezier::new(p(0, 0), p(0, 0), p(0, 0), p(0, 0));
            assert_eq!(
                arrange_line_segments_with_mixed_beziers(&[], &[q], &[point], &[], policy)
                    .unwrap_err(),
                hyperpath::LineMixedBezierArrangementError::UndecidablePointEquality
            );
        }
    }
}

/// The image 24t(1−t) reaches 6 despite equal endpoints. A line
/// containing 9/2 meets both visits at 1/4 and 3/4. Neither endpoint
/// comparison can establish a disjoint set or a singleton contact.
#[test]
fn retraced_cubic_keeps_inverse_visits_without_scheduling_a_walk() {
    use hyperpath::{
        LineCubicBezierIntersectionClass as Class, arrange_line_segments_with_cubic_beziers,
        arrange_line_segments_with_mixed_beziers,
    };
    for policy in POLICIES {
        for vertical in [false, true] {
            let point = |x| {
                if vertical {
                    Point2::new(r(0), x)
                } else {
                    Point2::new(x, r(0))
                }
            };
            let curves = [CubicBezier::new(
                point(r(0)),
                point(r(8)),
                point(r(8)),
                point(r(0)),
            )];
            for x in [2, 0] {
                let lines = [LinePathSegment::new(point(r(x)), point(rq(9, 2)), policy).unwrap()];
                let pair =
                    arrange_line_segments_with_cubic_beziers(&lines, &curves, policy).unwrap();
                assert_eq!(pair.events[0].class, Class::Unknown);
                assert!(pair.events[0].intersection.intersections.is_empty());
                assert_eq!(pair.cubic_breakpoints[0][1].parameter, rq(1, 4));
                assert_eq!(pair.cubic_breakpoints[0][2].parameter, rq(3, 4));
                let mixed =
                    arrange_line_segments_with_mixed_beziers(&lines, &[], &curves, &[], policy)
                        .unwrap();
                assert_eq!(mixed.cubic_events, pair.events);
                for graph in [&pair.cell_graph, &mixed.cell_graph] {
                    assert!(!graph.half_edges.is_empty());
                    assert!(graph.half_edges.iter().all(|h| h.next.is_none()));
                    assert!(graph.faces.is_empty());
                    assert!(graph.unresolved_walks.is_empty());
                    assert!(graph.loop_roles.is_empty());
                }
            }
        }
    }
}

/// The line y=1/2 cuts (t,t³) at an unmaterialized cube root. At
/// y=1/8 both charts can split at the exact witness t=1/2.
#[test]
fn cubic_crossing_successors_require_every_visit() {
    use hyperpath::{
        arrange_line_segments_with_cubic_beziers, arrange_line_segments_with_mixed_beziers,
    };
    for policy in POLICIES {
        let curves = [CubicBezier::new(
            p(0, 0),
            Point2::new(rq(1, 3), r(0)),
            Point2::new(rq(2, 3), r(0)),
            p(1, 1),
        )];
        for denominator in [2, 8] {
            let lines = [LinePathSegment::new(
                Point2::new(r(0), rq(1, denominator)),
                Point2::new(r(1), rq(1, denominator)),
                policy,
            )
            .unwrap()];
            let pair = arrange_line_segments_with_cubic_beziers(&lines, &curves, policy).unwrap();
            let mixed = arrange_line_segments_with_mixed_beziers(&lines, &[], &curves, &[], policy)
                .unwrap();
            assert_eq!(pair.algebraic_breakpoints.len(), 1);
            let split = denominator == 8;
            assert_eq!(
                pair.exact_algebraic_breakpoint_promotions.len(),
                usize::from(split)
            );
            for graph in [&pair.cell_graph, &mixed.cell_graph] {
                assert_eq!(graph.edges.len(), if split { 4 } else { 2 });
                assert!(graph.half_edges.iter().all(|h| h.next.is_some() == split));
            }
        }
    }
}

/// A retraced conic can promote both visits at x=3 while the pair
/// still lacks a complete overlap classification. Keep the split
/// incidence available but stop before assigning face successors.
#[test]
fn conic_promotions_alone_cannot_authorize_a_face_walk() {
    for policy in POLICIES {
        let lines = [LinePathSegment::new(p(1, 0), p(3, 0), policy).unwrap()];
        let curves =
            [RationalQuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0), r(1), policy).unwrap()];
        let pair =
            arrange_line_segments_with_rational_quadratic_beziers(&lines, &curves, policy).unwrap();
        let mixed =
            hyperpath::arrange_line_segments_with_mixed_beziers(&lines, &[], &[], &curves, policy)
                .unwrap();
        assert_eq!(pair.exact_algebraic_breakpoint_promotions.len(), 2);
        for graph in [&pair.cell_graph, &mixed.cell_graph] {
            assert_eq!(graph.half_edges.len(), 6);
            assert!(graph.half_edges.iter().all(|h| h.next.is_none()));
        }
    }
}

/// Roots of 3t(4096t−1)(t−2) at 0 and 1/4096 are closer than the
/// initial isolation width. The first must never stand for the second.
#[test]
fn close_cubic_roots_do_not_share_the_left_witness() {
    for policy in POLICIES {
        let curves = [CubicBezier::new(
            p(0, 0),
            p(1, 2),
            p(2, -8189),
            p(3, -12285),
        )];
        let lines = [LinePathSegment::new(p(0, 0), p(3, 0), policy).unwrap()];
        let pair =
            hyperpath::arrange_line_segments_with_cubic_beziers(&lines, &curves, policy).unwrap();
        assert_eq!(pair.events[0].intersection.algebraic_support_roots.len(), 3);
        let visits = pair
            .exact_algebraic_breakpoint_promotions
            .iter()
            .map(|p| p.cubic_parameter.clone())
            .collect::<Vec<_>>();
        assert_eq!(visits, vec![r(0), rq(1, 4096)]);
        assert_eq!(
            pair.cubic_breakpoints[0][1].point,
            Point2::new(rq(3, 4096), r(0))
        );
    }
}

/// A mixed-sign derivative control polygon can still give ±3(1−2t)².
/// Preserve the strict traversal across the stationary midpoint. Also
/// keep a disjoint result that needs the retraced curve's interior peak.
#[test]
fn cubic_overlap_checks_the_derivative_and_the_full_range() {
    use hyperpath::{
        LineCubicBezierIntersectionClass as Class,
        LineCubicBezierSupportOverlapMonotonicity as Motion, intersect_line_cubic_bezier,
    };
    for policy in POLICIES {
        let line = LinePathSegment::new(p(-2, 0), p(2, 0), policy).unwrap();
        for (a, b) in [(0, 1), (1, 0)] {
            let curve = CubicBezier::new(p(a, 0), p(b, 0), p(a, 0), p(b, 0));
            let report = intersect_line_cubic_bezier(&line, &curve, policy);
            assert_eq!(report.class, Class::Overlap);
            assert_eq!(
                report.support_overlap.unwrap().monotonicity,
                Motion::Monotone
            );
        }
        let curve = CubicBezier::new(p(0, 0), p(8, 0), p(8, 0), p(0, 0));
        let reflected = CubicBezier::new(p(0, 0), p(-8, 0), p(-8, 0), p(0, 0));
        for (x, expected) in [
            (-7, Class::Disjoint),
            (-6, Class::Unknown),
            (-5, Class::Unknown),
        ] {
            let line = LinePathSegment::new(p(x, 0), p(-8, 0), policy).unwrap();
            assert_eq!(
                intersect_line_cubic_bezier(&line, &reflected, policy).class,
                expected
            );
        }
        let beyond = LinePathSegment::new(p(7, 0), p(8, 0), policy).unwrap();
        assert_eq!(
            intersect_line_cubic_bezier(&beyond, &curve, policy).class,
            Class::Disjoint
        );
    }
}

/// On a separated crossing, preserve the original scalar constructor
/// counts. Passing the existing unit endpoints to the comparison fallback
/// must not construct another zero and one for every isolated root.
#[cfg(feature = "dispatch-trace")]
#[test]
fn selected_cubic_clip_reuses_unit_bounds() {
    use hyperpath::arrange_line_segments_with_cubic_beziers;
    use hyperreal::dispatch_trace;

    for policy in POLICIES {
        let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
        let lines = [LinePathSegment::new(p(0, 1), p(3, 1), policy).unwrap()];
        let schedule =
            || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy).unwrap();
        assert_eq!(schedule().algebraic_breakpoints.len(), 1);
        dispatch_trace::reset();
        let report = dispatch_trace::with_recording(schedule);
        let trace = dispatch_trace::take_trace();
        assert_eq!(report.algebraic_breakpoints.len(), 1);
        // Debug builds also replay the exact constant image.
        let zeros = if cfg!(debug_assertions) { 381 } else { 377 };
        assert_eq!(trace.path_count("real", "constructor", "zero"), zeros);
        assert_eq!(trace.path_count("real", "constructor", "one"), 35);
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }
}

/// On (3t²,2t³), y=1 selects x³=27/4. Both segment endpoints
/// cut through the first x enclosure. Check the two neighboring misses,
/// reversal and the shear (x,y) ↦ (x,x+y) with the same exact cut.
#[test]
fn selected_cubic_clip_uses_the_root_inside_the_enclosure() {
    use hyperpath::{
        LineCubicAlgebraicPointDomain::{InsideSegmentBounds, OutsideSegmentBounds},
        arrange_line_segments_with_cubic_beziers, arrange_line_segments_with_mixed_beziers,
    };
    for policy in POLICIES {
        for shear in [0, 1] {
            let curves = [CubicBezier::new(
                p(0, 0),
                p(0, 0),
                p(1, shear),
                p(3, 2 + 3 * shear),
            )];
            let point = |n| {
                let x = rq(n, 100000);
                Point2::new(x.clone(), r(1) + r(shear) * x)
            };
            for (a, b) in [
                (188988, 188989),
                (188989, 188988),
                (188987, 188988),
                (188989, 188990),
            ] {
                // Compare 4x³ with 27 on the common integer grid.
                let side = |n: i64| 4 * i128::from(n).pow(3) < 27 * 100000_i128.pow(3);
                let inside = side(a) != side(b);
                let lines = [LinePathSegment::new(point(a), point(b), policy).unwrap()];
                let report =
                    arrange_line_segments_with_cubic_beziers(&lines, &curves, policy).unwrap();
                let [root] = report.events[0]
                    .intersection
                    .algebraic_support_roots
                    .as_slice()
                else {
                    panic!("the support equation has one real solution");
                };
                assert_eq!(
                    root.point_image.segment_domain,
                    if inside {
                        InsideSegmentBounds
                    } else {
                        OutsideSegmentBounds
                    }
                );
                assert_eq!(report.algebraic_breakpoints.len(), usize::from(inside));
                if inside {
                    let visit = &report.algebraic_breakpoints[0];
                    assert_eq!(visit.cubic_parameter, root.parameter);
                    assert_eq!(visit.point_image, root.point_image);
                    let projection = visit.line_parameter.representation.as_ref().unwrap();
                    assert!(projection.is_valid());
                    assert_eq!(projection.interval_index, root.parameter.interval_index);
                    assert_eq!(report.algebraic_breakpoint_sequences.len(), 2);
                    assert_eq!(report.algebraic_source_spans.len(), 4);
                    assert!(report.exact_algebraic_breakpoint_promotions.is_empty());
                    assert!(
                        report
                            .cell_graph
                            .half_edges
                            .iter()
                            .all(|edge| edge.next.is_none())
                    );
                    let mixed =
                        arrange_line_segments_with_mixed_beziers(&lines, &[], &curves, &[], policy)
                            .unwrap();
                    assert_eq!(
                        mixed.cubic_algebraic_evidence.algebraic_breakpoints,
                        report.algebraic_breakpoints
                    );
                    assert!(
                        mixed
                            .cell_graph
                            .half_edges
                            .iter()
                            .all(|edge| edge.next.is_none())
                    );
                }
            }
        }
    }
}

/// A true cubic can meet the supporting line just beyond t=1 while
/// its point image is inside the segment. The inverse equations of
/// x=16t(1−t) at a small negative level also have only exterior roots.
#[test]
fn selected_cubic_and_conic_clip_exterior_parameters() {
    use hyperpath::{
        LineCubicAlgebraicPointDomain, LineCubicAlgebraicRootDomain,
        LineRationalQuadraticBezierInverseRootDomain, intersect_line_cubic_bezier,
    };
    for policy in POLICIES {
        let curve = CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2));
        for (n, domain) in [
            (20000001, LineCubicAlgebraicRootDomain::OutsideUnitInterval),
            (19999999, LineCubicAlgebraicRootDomain::InsideUnitInterval),
        ] {
            let y = rq(n, 10000000);
            let line =
                LinePathSegment::new(Point2::new(r(0), y.clone()), Point2::new(r(4), y), policy)
                    .unwrap();
            let raw = intersect_line_cubic_bezier(&line, &curve, policy);
            let [visit] = raw.algebraic_support_roots.as_slice() else {
                panic!("one real root")
            };
            assert_eq!(
                visit.point_image.segment_domain,
                LineCubicAlgebraicPointDomain::InsideSegmentBounds
            );
            assert_eq!(visit.parameter_domain, domain);
        }
        let line =
            LinePathSegment::new(Point2::new(rq(-1, 10000000), r(0)), p(1, 0), policy).unwrap();
        let conic = RationalQuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0), r(1), policy).unwrap();
        let report =
            arrange_line_segments_with_rational_quadratic_beziers(&[line], &[conic], policy)
                .unwrap();
        let inverse = &report.events[0]
            .intersection
            .support_overlap
            .as_ref()
            .unwrap()
            .inverse_boundary_roots;
        assert_eq!(inverse.len(), 2);
        for (boundary, domain) in inverse.iter().zip([
            LineRationalQuadraticBezierInverseRootDomain::OutsideUnitInterval,
            LineRationalQuadraticBezierInverseRootDomain::InsideUnitInterval,
        ]) {
            assert_eq!(boundary.roots.len(), 2);
            assert!(
                boundary
                    .roots
                    .iter()
                    .all(|root| root.parameter_domain == domain)
            );
        }
    }
}

/// The irrational segment length √5 exceeds the unique positive x
/// with 4x³=27. In either axis chart, the forward parameter lies
/// between 4/5 and 9/10. Reversal selects its complement.
#[test]
fn selected_cubic_clip_reuses_coordinates_for_radical_lines() {
    use hyperpath::arrange_line_segments_with_cubic_beziers;
    for policy in POLICIES {
        for vertical in [false, true] {
            let point = |x: Real, y: Real| {
                if vertical {
                    Point2::new(y, x)
                } else {
                    Point2::new(x, y)
                }
            };
            let curves = [CubicBezier::new(
                p(0, 0),
                p(0, 0),
                point(r(1), r(0)),
                point(r(3), r(2)),
            )];
            for reversed in [false, true] {
                let mut ends = [point(r(0), r(1)), point(r(5).sqrt().unwrap(), r(1))];
                if reversed {
                    ends.reverse();
                }
                let [start, end] = ends;
                let lines = [LinePathSegment::new(start, end, policy).unwrap()];
                let report =
                    arrange_line_segments_with_cubic_beziers(&lines, &curves, policy).unwrap();
                let [visit] = report.algebraic_breakpoints.as_slice() else {
                    panic!("expected the irrational projection")
                };
                let image = visit.line_parameter.representation.as_ref().unwrap();
                assert!(image.is_valid());
                assert_eq!(
                    image.constraint_index,
                    visit.cubic_parameter.constraint_index
                );
                assert_eq!(image.symbol, visit.cubic_parameter.symbol);
                assert_eq!(image.interval_index, visit.cubic_parameter.interval_index);
                let (lo, hi) = if reversed { (1, 2) } else { (8, 9) };
                assert_eq!(
                    hyperlimit::compare_reals(&image.interval.lower, &rq(lo, 10), policy).value(),
                    Some(std::cmp::Ordering::Greater)
                );
                assert_eq!(
                    hyperlimit::compare_reals(&image.interval.upper, &rq(hi, 10), policy).value(),
                    Some(std::cmp::Ordering::Less)
                );
                assert_eq!(report.algebraic_source_spans.len(), 4);
                assert!(report.exact_algebraic_breakpoint_promotions.is_empty());
            }
        }
    }
}

/// The cubic line equation 3t(2t²−1)=0 has three selections.
/// Only t=√2/2 reaches [1,3√2/2]. Its projection equals the included
/// endpoint even when both the x and line isolators straddle the cut.
/// Revalidate the isolator and check that it contains the expected
/// root. The polynomial alone also vanishes at other selections.
#[test]
fn selected_cubic_clip_includes_radical_endpoints() {
    use hyperpath::{LineCubicAlgebraicPointDomain, arrange_line_segments_with_cubic_beziers};
    for policy in POLICIES {
        let curves = [CubicBezier::new(p(0, 0), p(1, -1), p(2, -2), p(3, 3))];
        let hit = Point2::new(rq(3, 2) * r(2).sqrt().unwrap(), r(0));
        for (a, b, boundary) in [(p(1, 0), hit.clone(), r(1)), (hit, p(1, 0), r(0))] {
            let line = LinePathSegment::new(a, b, policy).unwrap();
            let report =
                arrange_line_segments_with_cubic_beziers(&[line], &curves, policy).unwrap();
            let roots = &report.events[0].intersection.algebraic_support_roots;
            assert_eq!(roots.len(), 3);
            assert!(roots[..2].iter().all(|r| r.point_image.segment_domain
                == LineCubicAlgebraicPointDomain::OutsideSegmentBounds));
            let [visit] = report.algebraic_breakpoints.as_slice() else {
                panic!("one endpoint visit")
            };
            assert_eq!(visit.cubic_parameter, roots[2].parameter);
            let projection = visit.line_parameter.representation.as_ref().unwrap();
            assert_eq!(projection.interval_index, roots[2].parameter.interval_index);
            assert_eq!(
                hypersolve::validate_algebraic_root_representation(projection, policy).status,
                hypersolve::AlgebraicRootValidationStatus::Valid
            );
            assert!(real_order(&projection.interval.lower, &boundary).is_le());
            assert!(real_order(&boundary, &projection.interval.upper).is_le());
            let residual = Real::eval_poly(&projection.polynomial_coefficients, &boundary);
            assert_eq!(
                hyperlimit::compare_reals(&residual, &r(0), policy).value(),
                Some(std::cmp::Ordering::Equal)
            );
        }
    }
}

/// A rational parameter witness on a radical-length segment still
/// supplies exact native split points to the mixed scheduler.
#[test]
fn selected_cubic_clip_promotes_a_native_visit_on_a_radical_line() {
    use hyperpath::arrange_line_segments_with_mixed_beziers;
    for policy in POLICIES {
        let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
        let y = rq(1, 4);
        let length = r(5).sqrt().unwrap();
        let lines = [LinePathSegment::new(
            Point2::new(r(0), y.clone()),
            Point2::new(length.clone(), y.clone()),
            policy,
        )
        .unwrap()];
        let report =
            arrange_line_segments_with_mixed_beziers(&lines, &[], &curves, &[], policy).unwrap();
        let [visit] = report
            .cubic_algebraic_evidence
            .exact_algebraic_breakpoint_promotions
            .as_slice()
        else {
            panic!("one native split")
        };
        assert_eq!(visit.cubic_parameter, rq(1, 2));
        assert_eq!(visit.point, Point2::new(rq(3, 4), y));
        assert_eq!(
            hyperlimit::compare_reals(&(&visit.line_parameter * &length), &rq(3, 4), policy)
                .value(),
            Some(std::cmp::Ordering::Equal)
        );
        assert_eq!(report.line_fragments.len(), 2);
        assert_eq!(report.cubic_fragments.len(), 2);
        assert!(
            report
                .cell_graph
                .half_edges
                .iter()
                .all(|edge| edge.next.is_some())
        );
    }
}

/// With the initial selection admitted, a separate budget can still
/// refuse the comparison against a narrow segment. Retry the same
/// inputs without replacing the selected crossing by a native witness.
#[test]
fn selected_cubic_clip_denial_and_retry() {
    use hyperpath::{
        BezierContactFailure, LineCubicBezierArrangementError,
        arrange_line_segments_with_cubic_beziers,
    };
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    for policy in POLICIES {
        let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
        let wide = LinePathSegment::new(p(0, 1), p(3, 1), policy).unwrap();
        let narrow = LinePathSegment::new(
            Point2::new(rq(188988, 100000), r(1)),
            Point2::new(rq(188989, 100000), r(1)),
            policy,
        )
        .unwrap();
        let schedule = |line| {
            arrange_line_segments_with_cubic_beziers(std::slice::from_ref(line), &curves, policy)
        };
        let budget = WorkBudget {
            refinements: 256,
            promotions: 16,
        };
        let control = with_budget(budget, || schedule(&wide));
        assert_eq!(
            control.result.unwrap().unwrap().algebraic_breakpoints.len(),
            1
        );
        let limit = WorkBudget {
            refinements: control.usage.refinements,
            ..budget
        };
        let denied = with_budget(limit, || {
            assert_eq!(
                schedule(&narrow).unwrap_err(),
                LineCubicBezierArrangementError::ContactFailure(BezierContactFailure::WorkDenied)
            )
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let report = with_budget(budget, || schedule(&narrow))
            .result
            .unwrap()
            .unwrap();
        assert_eq!(report.algebraic_breakpoints.len(), 1);
        assert!(report.exact_algebraic_breakpoint_promotions.is_empty());
    }
}

/// The cube function strictly orders two levels closer than the initial
/// isolation width. Repeated levels select the same irrational parameter.
#[test]
fn selected_cubic_order_distinguishes_close_and_repeated_levels() {
    use hyperpath::{
        LineCubicBezierAlgebraicBreakpointOrderClass as Order,
        LineCubicBezierAlgebraicBreakpointSequenceBlocker as Blocker,
        arrange_line_segments_with_cubic_beziers,
    };
    for policy in POLICIES {
        let curves = [CubicBezier::new(p(0, 0), p(1, 0), p(2, 0), p(3, 1))];
        let line = |y: Real| {
            LinePathSegment::new(Point2::new(r(0), y.clone()), Point2::new(r(3), y), policy)
                .unwrap()
        };
        let lower = line(rq(1, 2));
        let upper = line(rq(524289, 1048576));
        let pair = arrange_line_segments_with_cubic_beziers(
            &[upper, lower.clone(), lower],
            &curves,
            policy,
        )
        .unwrap();
        assert_eq!(pair.algebraic_breakpoints.len(), 3);
        assert_eq!(
            pair.algebraic_breakpoint_orders
                .iter()
                .map(|o| o.cubic_order.unwrap())
                .collect::<Vec<_>>(),
            [Order::After, Order::After, Order::Equal]
        );
        assert_eq!(
            pair.algebraic_breakpoint_sequences[0].blockers,
            [Blocker::EqualOrder { left: 1, right: 2 }]
        );
        assert!(pair.exact_algebraic_breakpoint_promotions.is_empty());
        assert!(pair.cell_graph.half_edges.iter().all(|h| h.next.is_none()));
    }
}

/// Two translates of (3t,t³) intersect one line at distinct selected
/// abscissae. Reversing the line reverses only the projected order.
#[test]
fn selected_cubic_projected_order_tracks_line_direction() {
    use hyperpath::{
        LineCubicBezierAlgebraicBreakpointOrderClass as Order,
        arrange_line_segments_with_cubic_beziers,
    };
    for policy in POLICIES {
        let curves = [r(0), rq(1, 1048576)].map(|dx| {
            let at = |x, y| Point2::new(r(x) + dx.clone(), r(y));
            CubicBezier::new(at(0, 0), at(1, 0), at(2, 0), at(3, 1))
        });
        for (a, b, order, sequence) in [(0, 4, Order::Before, [0, 1]), (4, 0, Order::After, [1, 0])]
        {
            let line = LinePathSegment::new(
                Point2::new(r(a), rq(1, 2)),
                Point2::new(r(b), rq(1, 2)),
                policy,
            )
            .unwrap();
            let report =
                arrange_line_segments_with_cubic_beziers(&[line], &curves, policy).unwrap();
            assert_eq!(report.algebraic_breakpoint_orders.len(), 1);
            assert_eq!(
                report.algebraic_breakpoint_orders[0].line_order,
                Some(order)
            );
            assert_eq!(report.algebraic_breakpoint_orders[0].cubic_order, None);
            assert_eq!(
                report
                    .algebraic_breakpoint_sequences
                    .last()
                    .unwrap()
                    .breakpoints,
                sequence
            );
            assert_eq!(report.algebraic_source_spans.len(), 7);
            assert_eq!(report.algebraic_endpoint_envelopes.len(), 7);
            assert_eq!(report.line_breakpoints[0].len(), 2);
        }
    }
}

/// On the line image t³ a reversed short segment orders its two
/// endpoint visits oppositely to the cubic. Neither visit is rational.
#[test]
fn selected_cubic_inverses_keep_independent_chart_orders() {
    use hyperpath::{
        LineCubicBezierAlgebraicOverlapBreakpointOrderClass as Order,
        arrange_line_segments_with_cubic_beziers,
    };
    for policy in POLICIES {
        let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(0, 0), p(1, 0))];
        let line = LinePathSegment::new(
            Point2::new(rq(524289, 1048576), r(0)),
            Point2::new(rq(1, 2), r(0)),
            policy,
        )
        .unwrap();
        let report = arrange_line_segments_with_cubic_beziers(&[line], &curves, policy).unwrap();
        let pair = &report.algebraic_overlap_breakpoint_orders[0];
        assert_eq!(pair.cubic_order, Some(Order::After));
        assert_eq!(pair.line_order, Some(Order::Before));
        assert_eq!(
            report.algebraic_overlap_breakpoint_sequences[0].breakpoints,
            [1, 0]
        );
        assert_eq!(
            report.algebraic_overlap_breakpoint_sequences[1].breakpoints,
            [0, 1]
        );
        assert_eq!(report.algebraic_overlap_source_spans.len(), 6);
        assert!(
            report
                .exact_algebraic_overlap_breakpoint_promotions
                .is_empty()
        );
    }
}

/// Each boundary of a short segment has two irrational visits to
/// x=16t(1−t). The two branches traverse the boundaries in opposite order.
#[test]
fn selected_conic_inverses_order_both_branches() {
    for policy in POLICIES {
        let curves =
            [RationalQuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0), r(1), policy).unwrap()];
        let line =
            LinePathSegment::new(p(1, 0), Point2::new(rq(1048577, 1048576), r(0)), policy).unwrap();
        let report =
            arrange_line_segments_with_rational_quadratic_beziers(&[line], &curves, policy)
                .unwrap();
        assert_eq!(
            report.algebraic_breakpoint_sequences[0].breakpoints,
            [0, 2, 3, 1]
        );
        assert_eq!(report.algebraic_source_spans.len(), 5);
        assert_eq!(report.algebraic_endpoint_envelopes[2].x_upper, r(4));
        assert!(report.exact_algebraic_breakpoint_promotions.is_empty());
    }
}

/// A selected non-dyadic rational must survive both an interior cut
/// and a line ending exactly at the cut. Test both signs of the leading
/// coefficient and replay the restriction on its own local parameter.
#[test]
fn selected_cubic_rational_visit_survives_clipping() {
    use hyperpath::{
        arrange_line_segments_with_cubic_beziers, arrange_line_segments_with_mixed_beziers,
    };
    for policy in POLICIES {
        for d in [3, 67, 1009] {
            for sign in [1, -1] {
                let curves = [CubicBezier::new(p(0, 0), p(1, 0), p(2, 0), p(3, sign))];
                let height = rq(sign, d * d * d);
                let hit = Point2::new(rq(3, d), height.clone());
                for (end, count) in [(hit.clone(), 1), (Point2::new(r(3), height.clone()), 2)] {
                    let lines =
                        [
                            LinePathSegment::new(Point2::new(r(0), height.clone()), end, policy)
                                .unwrap(),
                        ];
                    let report =
                        arrange_line_segments_with_cubic_beziers(&lines, &curves, policy).unwrap();
                    assert_eq!(
                        report.exact_algebraic_breakpoint_promotions.len(),
                        1,
                        "d={d} count={count}"
                    );
                    let promotion = &report.exact_algebraic_breakpoint_promotions[0];
                    assert_eq!(promotion.cubic_parameter, rq(1, d));
                    assert_eq!(promotion.point, hit);
                    assert_eq!(
                        promotion.line_parameter,
                        if count == 1 { r(1) } else { rq(1, d) }
                    );
                    assert_eq!(report.line_fragments.len(), count);
                    assert_eq!(report.cubic_fragments.len(), 2);
                    assert_eq!(
                        report.cubic_fragments[0]
                            .curve
                            .eval(BezierParameter::new(1, 2).unwrap()),
                        Point2::new(rq(3, 2 * d), rq(sign, 8 * d * d * d))
                    );
                    assert!(
                        report
                            .cell_graph
                            .half_edges
                            .iter()
                            .all(|h| h.next.is_some())
                    );
                    let mixed =
                        arrange_line_segments_with_mixed_beziers(&lines, &[], &curves, &[], policy)
                            .unwrap();
                    assert_eq!(mixed.cubic_fragments, report.cubic_fragments);
                    assert_eq!(
                        mixed
                            .cubic_algebraic_evidence
                            .exact_algebraic_breakpoint_promotions,
                        report.exact_algebraic_breakpoint_promotions
                    );
                }
            }
        }
    }
}

/// Inverse equations retain rational branch visits even when ordinary
/// bisection cannot land on their denominators.
#[test]
fn selected_rational_overlap_visits_replay_in_source_order() {
    for policy in POLICIES {
        let conic = RationalQuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0), r(1), policy).unwrap();
        let boundary = Point2::new(rq(16 * 66, 67 * 67), r(0));
        let line = LinePathSegment::new(boundary.clone(), p(5, 0), policy).unwrap();
        let report =
            arrange_line_segments_with_rational_quadratic_beziers(&[line], &[conic], policy)
                .unwrap();
        assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 2);
        assert_eq!(report.conic_breakpoints[0][1].parameter, rq(1, 67));
        assert_eq!(report.conic_breakpoints[0][2].parameter, rq(66, 67));
        assert_eq!(report.conic_breakpoints[0][2].point, boundary);
        let cubic = CubicBezier::new(p(0, 0), p(0, 0), p(0, 0), p(1, 0));
        let line = LinePathSegment::new(
            Point2::new(rq(8, 67 * 67 * 67), r(0)),
            Point2::new(rq(1, 67 * 67 * 67), r(0)),
            policy,
        )
        .unwrap();
        let report =
            hyperpath::arrange_line_segments_with_cubic_beziers(&[line], &[cubic], policy).unwrap();
        assert_eq!(
            report.exact_algebraic_overlap_breakpoint_promotions.len(),
            2
        );
        assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 67));
        assert_eq!(report.cubic_breakpoints[0][2].parameter, rq(2, 67));
        assert!(
            report
                .cell_graph
                .half_edges
                .iter()
                .all(|h| h.next.is_none())
        );
    }
}

/// A denied isolation cannot publish a partial graph or poison the retry.
/// For 2t³=1 the isolator already excludes every multiple of 1/2.
#[test]
fn selected_cubic_retry_skips_impossible_rational_search() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    for policy in POLICIES {
        let curves = [CubicBezier::new(p(0, 0), p(1, 0), p(2, 0), p(3, 1))];
        let lines = [LinePathSegment::new(
            Point2::new(r(0), rq(1, 2)),
            Point2::new(r(3), rq(1, 2)),
            policy,
        )
        .unwrap()];
        let arrange =
            || hyperpath::arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        let denied = with_budget(WorkBudget::ZERO, arrange);
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let report = with_budget(
            WorkBudget {
                refinements: 64,
                promotions: 64,
            },
            arrange,
        )
        .result
        .unwrap()
        .unwrap();
        assert_eq!(report.algebraic_breakpoints.len(), 1);
        assert!(report.exact_algebraic_breakpoint_promotions.is_empty());
        assert!(
            report
                .cell_graph
                .half_edges
                .iter()
                .all(|h| h.next.is_none())
        );
    }
}

/// A large leading coefficient can leave many rational candidates
/// after refinement. Preserve the small root of (3t−1)(3·2^300 t²+3).
#[test]
fn selected_cubic_large_lead_retains_small_denominator() {
    for policy in POLICIES {
        let n = (0..300).fold(r(1), |a, _| a * r(2));
        let curves = [CubicBezier::new(
            p(0, -3),
            p(1, 0),
            Point2::new(r(2), r(3) - &n),
            Point2::new(r(3), r(6) + r(6) * n),
        )];
        let lines = [LinePathSegment::new(p(0, 0), p(3, 0), policy).unwrap()];
        let report =
            hyperpath::arrange_line_segments_with_cubic_beziers(&lines, &curves, policy).unwrap();
        assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 1);
        assert_eq!(
            report.exact_algebraic_breakpoint_promotions[0].cubic_parameter,
            rq(1, 3)
        );
        assert_eq!(report.cubic_breakpoints[0][1].point, p(1, 0));
    }
}

/// With zero middle weight the diagonal conic is (5,5) times
/// t²/((1−t)²+t²). The off-line control plays no role in the image.
#[test]
fn direct_zero_weight_conic_overlaps_in_both_line_directions() {
    use hyperpath::{
        LineRationalQuadraticBezierIntersectionClass as Class,
        arrange_line_segments_with_mixed_beziers, intersect_line_rational_quadratic_bezier,
    };
    for policy in POLICIES {
        let curve =
            RationalQuadraticBezier::new(p(0, 0), p(-4, 11), p(5, 5), r(0), policy).unwrap();
        for (a, b) in [(1, 4), (4, 1)] {
            let line = LinePathSegment::new(p(a, a), p(b, b), policy).unwrap();
            let contact = intersect_line_rational_quadratic_bezier(&line, &curve, policy);
            assert_eq!(contact.class, Class::Overlap);
            assert_eq!(contact.intersections.len(), 2);
            for (i, n) in [1, 2].into_iter().enumerate() {
                assert_eq!(contact.intersections[i].parameter, rq(n, 3));
                assert_eq!(contact.intersections[i].point, p(n * n, n * n));
            }
            let lines = std::slice::from_ref(&line);
            let curves = std::slice::from_ref(&curve);
            let report =
                arrange_line_segments_with_rational_quadratic_beziers(lines, curves, policy)
                    .unwrap();
            assert_eq!(report.events[0].intersection, contact);
            assert_eq!(report.conic_fragments.len(), 3);
            let middle = &report.conic_fragments[1];
            assert_eq!(middle.start.point, p(1, 1));
            assert_eq!(middle.end.point, p(4, 4));
            assert_eq!(middle.control.w, rq(4, 9));
            let mixed =
                arrange_line_segments_with_mixed_beziers(lines, &[], &[], curves, policy).unwrap();
            assert_eq!(mixed.rational_quadratic_events[0].intersection, contact);
        }
        for (a, b, class) in [(5, 7, Class::OnePoint), (6, 7, Class::Disjoint)] {
            let line = LinePathSegment::new(p(a, a), p(b, b), policy).unwrap();
            let contact = intersect_line_rational_quadratic_bezier(&line, &curve, policy);
            assert_eq!(contact.class, class);
            if a == 5 {
                assert_eq!(contact.intersections[0].parameter, r(1));
            } else {
                assert!(contact.intersections.is_empty());
            }
        }
    }
}

/// Both lines meet the retraced vertical image at its lower endpoint.
/// The turnaround makes the parameter root double even though the
/// outgoing ray is transverse to the line.
#[test]
fn direct_stationary_quadratic_contact_is_transverse() {
    for policy in POLICIES {
        let curve = QuadraticBezier::new(p(0, 1), p(0, -1), p(0, 1));
        for slope in [0, 1] {
            let line = LinePathSegment::new(p(-1, -slope), p(1, slope), policy).unwrap();
            let contact = intersect_line_quadratic_bezier(&line, &curve, policy);
            assert_eq!(contact.class, Contact::OnePoint);
            assert_eq!(contact.intersections.len(), 1);
            assert_eq!(contact.intersections[0].parameter, rq(1, 2));
            assert_eq!(contact.intersections[0].point, p(0, 0));
            let report = arrange_line_segments_with_quadratic_beziers(
                &[line],
                std::slice::from_ref(&curve),
                policy,
            )
            .unwrap();
            assert_eq!(report.events[0].class, Contact::OnePoint);
            assert_eq!(report.bezier_fragments.len(), 2);
        }
    }
}

/// A degree-elevated vertical quadratic has the same transverse
/// turnaround at t=1/2. A semicubical cusp also has a vertical tangent.
#[test]
fn direct_stationary_cubic_contact_is_transverse() {
    use hyperpath::{LineCubicBezierIntersectionClass as Class, intersect_line_cubic_bezier};
    for policy in POLICIES {
        for slope in [0, 1] {
            let line = LinePathSegment::new(p(-1, -slope), p(1, slope), policy).unwrap();
            for k in [0, 1] {
                // x=k(2t−1)³, y=slope*x+3(2t−1)².
                let lift = |x, y| p(k * x, slope * k * x + y);
                let curve = CubicBezier::new(lift(-1, 3), lift(1, -1), lift(-1, -1), lift(1, 3));
                let contact = intersect_line_cubic_bezier(&line, &curve, policy);
                assert_eq!(contact.class, Class::OnePoint);
                assert_eq!(contact.intersections.len(), 1);
                assert_eq!(contact.intersections[0].parameter, rq(1, 2));
                assert_eq!(contact.intersections[0].point, p(0, 0));
            }
        }
    }
}

/// The first nonzero departure of this zero-weight conic is vertical
/// at both ends, even though its first derivative vanishes there.
#[test]
fn direct_stationary_conic_endpoint_is_transverse() {
    use hyperpath::{
        LineRationalQuadraticBezierIntersectionClass as Class,
        intersect_line_rational_quadratic_bezier,
    };
    for policy in POLICIES {
        let curve = RationalQuadraticBezier::new(p(0, 0), p(9, 2), p(0, 4), r(0), policy).unwrap();
        for slope in [0, 1] {
            for (y, t) in [(0, 0), (4, 1)] {
                let line = LinePathSegment::new(p(-1, y - slope), p(1, y + slope), policy).unwrap();
                let contact = intersect_line_rational_quadratic_bezier(&line, &curve, policy);
                assert_eq!(contact.class, Class::OnePoint);
                assert_eq!(contact.intersections.len(), 1);
                assert_eq!(contact.intersections[0].parameter, r(t));
                assert_eq!(contact.intersections[0].point, p(0, y));
            }
        }
    }
}

/// Distinguish absent source curves from malformed per-source event lists.
#[test]
fn direct_subdivision_preserves_event_list_counts() {
    use hyperpath::BezierArrangementError as Error;
    for policy in POLICIES {
        let quadratic = QuadraticBezier::new(p(0, 0), p(1, 2), p(2, 0));
        let cubic = CubicBezier::new(p(0, 0), p(1, 2), p(2, 2), p(3, 0));
        let conic = RationalQuadraticBezier::new(p(0, 0), p(1, 2), p(2, 0), r(2), policy).unwrap();
        assert_eq!(
            arrange_quadratic_beziers(&[], &[], policy).unwrap_err(),
            Error::EmptyInput
        );
        for events in [vec![], vec![vec![], vec![]]] {
            let errors = [
                arrange_quadratic_beziers(std::slice::from_ref(&quadratic), &events, policy)
                    .unwrap_err(),
                arrange_cubic_beziers(std::slice::from_ref(&cubic), &events, policy).unwrap_err(),
                arrange_rational_quadratic_beziers(std::slice::from_ref(&conic), &events, policy)
                    .unwrap_err(),
            ];
            for error in errors {
                assert_eq!(
                    error,
                    Error::EventCountMismatch {
                        curves: 1,
                        event_lists: events.len()
                    }
                );
            }
        }
    }
}

/// Check the stored conic coefficients and reconstruct N′W−NW′
/// in the standard Bernstein basis, including the nonunit weight case.
#[test]
fn direct_conic_derivative_controls_replay_the_quotient_rule() {
    for policy in POLICIES {
        for weight in [0, 1, 2] {
            let conic =
                RationalQuadraticBezier::new(p(3, 1), p(3, 4), p(3, 9), r(weight), policy).unwrap();
            let line = LinePathSegment::new(p(3, 10), p(3, 0), policy).unwrap();
            let report = hyperpath::intersect_line_rational_quadratic_bezier(&line, &conic, policy);
            let support = report.support_overlap.unwrap();
            assert_eq!(
                support.hodograph_numerator_controls,
                [r(3 * weight), r(8), r(5 * weight)]
            );
            let [a, b, c] = support.derivative_numerator_bernstein();
            assert_eq!(a, r(6 * weight));
            assert_eq!(b, r(8));
            assert_eq!(c, r(10 * weight));
            // At t=1/2, W=(1+w)/2 and W′=0, while N′=9−1.
            let numerator = (a + r(2) * b + c) * rq(1, 4);
            let w = rq(1 + weight, 2);
            assert_eq!(numerator, r(8) * &w);
            assert_eq!(
                numerator,
                conic
                    .derivative(BezierParameter::new(1, 2).unwrap())
                    .unwrap()
                    .y
                    * &w
                    * w
            );
        }
    }
}

/// A point segment selects the vertex of the arch but has no tangent
/// direction. Its cached horizontal axis only chooses a support equation.
#[test]
fn direct_point_segment_has_no_tangent_direction() {
    use hyperpath::{
        LineCubicBezierIntersectionClass as Cubic,
        LineRationalQuadraticBezierIntersectionClass as Conic, intersect_line_cubic_bezier,
        intersect_line_rational_quadratic_bezier,
    };
    for policy in POLICIES {
        let line = LinePathSegment::new(p(3, 3), p(3, 3), policy).unwrap();
        let quad = QuadraticBezier::new(p(0, 0), p(3, 6), p(6, 0));
        let cubic = CubicBezier::new(p(0, 0), p(2, 4), p(4, 4), p(6, 0));
        let conic = RationalQuadraticBezier::new(p(0, 0), p(3, 6), p(6, 0), r(1), policy).unwrap();
        let q = intersect_line_quadratic_bezier(&line, &quad, policy);
        let c = intersect_line_cubic_bezier(&line, &cubic, policy);
        let r = intersect_line_rational_quadratic_bezier(&line, &conic, policy);
        assert_eq!(
            (q.class, c.class, r.class),
            (Contact::OnePoint, Cubic::OnePoint, Conic::OnePoint)
        );
        for point in [
            &q.intersections[0].point,
            &c.intersections[0].point,
            &r.intersections[0].point,
        ] {
            assert_eq!(point, line.start());
        }
        for parameter in [
            &q.intersections[0].parameter,
            &c.intersections[0].parameter,
            &r.intersections[0].parameter,
        ] {
            assert_eq!(parameter, &rq(1, 2));
        }
    }
}

/// Locate the stored vertex at `at` by structural equality. Read each
/// outgoing branch’s destination in graph order, independent of input
/// indices and the choice of forward half-edge.
fn departures(graph: &CurveArrangementCellGraph, at: &Point2) -> Vec<Point2> {
    let origin = graph.vertices.iter().find(|v| &v.point == at).unwrap();
    origin
        .outgoing_half_edges
        .iter()
        .map(|&h| graph.vertices[graph.half_edges[h].to].point.clone())
        .collect()
}

/// The graphs with x = 3t and y = 3t² ± t³ bracket y = 3t².
/// Adding t³ to x lowers the middle graph at fourth order. The cusps
/// (3t², ±t³) have unbounded curvature and lie outside all four.
#[test]
fn cubic_departures_separate_beyond_curvature() {
    for policy in POLICIES {
        for reverse in [false, true] {
            let mut curves = [
                (1, 3, 4),
                (1, 3, 3),
                (0, 3, 1),
                (1, 3, 2),
                (1, 4, 3),
                (0, 3, -1),
            ]
            .map(|(first, x, y)| {
                let (second, height) = if first == 0 { (1, 0) } else { (2, 1) };
                let mut controls = [p(0, 0), p(first, 0), p(second, height), p(x, y)];
                if reverse {
                    controls.reverse();
                }
                let [a, b, c, d] = controls;
                CubicBezier::new(a, b, c, d)
            });
            for _ in 0..2 {
                let report =
                    arrange_cubic_beziers(&curves, &vec![vec![]; curves.len()], policy).unwrap();
                assert_eq!(
                    departures(&report.cell_graph, &p(0, 0)),
                    [p(3, -1), p(3, 2), p(4, 3), p(3, 3), p(3, 4), p(3, 1)]
                );
                curves.reverse();
            }
        }
    }
}

/// With middle weight k and endpoint (0,k²), the local graph obeys
/// x² = 4y(1−x−y/k²). Larger k lowers the fourth-order coefficient.
#[test]
fn conic_departures_separate_at_fourth_order() {
    for policy in POLICIES {
        for reverse in [false, true] {
            let mut curves = [1, 2, 3].map(|k| {
                let mut ends = [p(0, 0), p(0, k * k)];
                if reverse {
                    ends.reverse();
                }
                let [a, b] = ends;
                RationalQuadraticBezier::new(a, p(1, 0), b, r(k), policy).unwrap()
            });
            for _ in 0..2 {
                let report = arrange_rational_quadratic_beziers(
                    &curves,
                    &vec![vec![]; curves.len()],
                    policy,
                )
                .unwrap();
                assert_eq!(
                    departures(&report.cell_graph, &p(0, 0)),
                    [p(0, 9), p(0, 4), p(0, 1)]
                );
                curves.reverse();
            }
        }
    }
}

/// The coefficient of x² is h/(4s²) for x = 2st, y = ht².
/// Doubling the speed while tripling the height reduces the curvature.
#[test]
fn quadratic_departures_account_for_parameter_speed() {
    for policy in POLICIES {
        let curves = [(1, 1), (2, 3), (1, -1), (2, -3)]
            .map(|(s, h)| QuadraticBezier::new(p(0, 0), p(s, 0), p(2 * s, h)));
        let report =
            arrange_quadratic_beziers(&curves, &vec![vec![]; curves.len()], policy).unwrap();
        assert_eq!(
            departures(&report.cell_graph, &p(0, 0)),
            [p(2, -1), p(4, -3), p(4, 3), p(2, 1)]
        );
    }
}

/// Two cusps can share the leading |y|^(2/3) coefficient. At fixed |y|
/// the larger x displacement puts a branch closer to the tangent on either side.
#[test]
fn same_side_cusps_use_both_terms_of_the_inverse_graph() {
    for policy in POLICIES {
        let curves = [(3, 1), (4, -1), (3, -2), (4, 1), (3, -1), (3, 2)]
            .map(|(x, y)| CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(x, y)));
        let report = arrange_cubic_beziers(&curves, &vec![vec![]; curves.len()], policy).unwrap();
        assert_eq!(
            departures(&report.cell_graph, &p(0, 0)),
            [p(3, -2), p(3, -1), p(4, -1), p(4, 1), p(3, 1), p(3, 2)]
        );
    }
}

/// The sign of a tiny hidden quadratic departure cannot be replaced by
/// insertion order or an approximate zero, even in an open graph.
#[test]
fn unresolved_departure_blocks_cell_order() {
    for policy in POLICIES {
        let curves = [
            QuadraticBezier::new(p(0, 0), p(1, 0), Point2::new(r(2), hidden_positive())),
            QuadraticBezier::new(p(0, 0), p(2, 0), p(4, 0)),
        ];
        assert_eq!(
            arrange_quadratic_beziers(&curves, &[vec![], vec![]], policy).unwrap_err(),
            hyperpath::BezierArrangementError::UndecidableCellOrder { vertex: 0 }
        );
    }
}

/// The retraced x coordinate 12t(1−t) has two visits to [0, 3]. The single
/// visit has exactly the controls of its left half. Each source may contribute
/// at most one visit per edge, regardless of which source arrives first.
#[test]
fn coincident_bezier_sources_preserve_each_retraced_visit() {
    for policy in POLICIES {
        let half = BezierParameter::new(1, 2).unwrap();
        for order in [[0, 1], [1, 0], [1, 1]] {
            let events = order.map(|i| if i == 0 { vec![] } else { vec![half] });
            let quadratics = order.map(|i| {
                let (control, end) = [(3, 3), (6, 0)][i];
                QuadraticBezier::new(p(0, 0), p(control, 0), p(end, 0))
            });
            let cubics = order.map(|i| {
                let (a, b, end) = [(2, 3, 3), (4, 4, 0)][i];
                CubicBezier::new(p(0, 0), p(a, 0), p(b, 0), p(end, 0))
            });
            let conics = quadratics.clone().map(|q| {
                RationalQuadraticBezier::new(
                    q.start().clone(),
                    q.control().clone(),
                    q.end().clone(),
                    r(1),
                    policy,
                )
                .unwrap()
            });
            let q = arrange_quadratic_beziers(&quadratics, &events, policy).unwrap();
            let c = arrange_cubic_beziers(&cubics, &events, policy).unwrap();
            let w = arrange_rational_quadratic_beziers(&conics, &events, policy).unwrap();
            let expected = match order {
                [0, 1] => [vec![0, 1], vec![2]],
                [1, 0] => [vec![0, 2], vec![1]],
                _ => [vec![0, 2], vec![1, 3]],
            };
            for graph in [&q.cell_graph, &c.cell_graph, &w.cell_graph] {
                assert_eq!(
                    graph.edges.iter().map(|e| &e.fragments).collect::<Vec<_>>(),
                    expected.each_ref()
                );
                assert_eq!(graph.vertices.len(), 2);
                assert_eq!(graph.half_edges.len(), 4);
                assert!(graph.faces.is_empty());
                assert!(graph.unresolved_walks.is_empty());
                assert!(graph.loop_roles.is_empty());
            }
        }
    }
}

/// The split return follows the same chord in both directions. The cap
/// above it has x = 3−4t+t² and y = 6t(1−t). Integrating y(4−2t)
/// over the unit interval gives area three.
/// The coincident departures must keep both nonzero walks intact.
#[test]
fn retraced_chord_preserves_cap_walks() {
    for policy in POLICIES {
        let half = BezierParameter::new(1, 2).unwrap();
        let retrace = QuadraticBezier::new(p(0, 0), p(6, 0), p(0, 0));
        let cut = arrange_quadratic_beziers(std::slice::from_ref(&retrace), &[vec![half]], policy)
            .unwrap();
        let cap = QuadraticBezier::new(p(3, 0), p(1, 3), p(0, 0));
        for part in &cut.fragments {
            let report = arrange_quadratic_beziers(
                &[retrace.clone(), part.curve.clone(), cap.clone()],
                &[vec![half], vec![], vec![]],
                policy,
            )
            .unwrap();
            assert_eq!(report.cell_graph.edges.len(), 3);
            check_faces(&report.cell_graph, r(6));
        }
    }
}

/// A line and its degree-elevated copy remain different edge kinds.
/// Both border the same zero-area walk. The quadratic cap still has
/// doubled area six in either direction of the line.
#[test]
fn line_and_quadratic_chords_preserve_cap_walks() {
    for policy in POLICIES {
        for (a, b) in [(0, 3), (3, 0)] {
            let line = LinePathSegment::new(p(a, 0), p(b, 0), policy).unwrap();
            let chord = QuadraticBezier::new(p(0, 0), Point2::new(rq(3, 2), r(0)), p(3, 0));
            let cap = QuadraticBezier::new(p(3, 0), p(1, 3), p(0, 0));
            let report =
                arrange_line_segments_with_quadratic_beziers(&[line], &[chord, cap], policy)
                    .unwrap();
            assert_eq!(report.cell_graph.edges.len(), 3);
            check_faces(&report.cell_graph, r(6));
        }
    }
}

/// Five distinct collinear parameterizations force the larger rank buffer.
/// At each end their order must reverse, leaving four zero-area walks and
/// the two directed walks around the cap, independent of input order.
#[test]
fn coincident_chord_order_reverses_at_the_other_vertex() {
    for policy in POLICIES {
        let mut curves = (1..=5)
            .map(|x| QuadraticBezier::new(p(0, 0), Point2::new(rq(x, 2), r(0)), p(3, 0)))
            .collect::<Vec<_>>();
        curves.push(QuadraticBezier::new(p(3, 0), p(1, 3), p(0, 0)));
        for _ in 0..2 {
            let report =
                arrange_quadratic_beziers(&curves, &vec![vec![]; curves.len()], policy).unwrap();
            let graph = &report.cell_graph;
            assert_eq!(graph.edges.len(), 6);
            check_faces(graph, r(6));
            assert!(graph.faces.iter().all(|face| face.half_edges.len() == 2));
            for (i, half) in graph.half_edges.iter().enumerate() {
                let next = &graph.half_edges[half.next.unwrap()];
                assert_eq!(next.next, Some(i));
                assert_ne!(half.edge, next.edge);
            }
            curves.reverse();
        }
    }
}

/// Travel from left to right above the chord for positive r. Negating r
/// supplies the lower return with the same endpoints and opposite traversal.
fn lens_cap(r: i64, weight: Real, policy: PredicatePolicy) -> RationalQuadraticBezier {
    RationalQuadraticBezier::new(p(-r, 0), p(0, 2 * r), p(r, 0), weight, policy).unwrap()
}

/// The unit-weight inner parabolas bound `|y| <= 1 - x²`. Throughout
/// `|x| <= 1` both outer caps are at least 63/8 from the chord at unit
/// weight. Increasing the upper weight keeps that cap outside the inner
/// box. Losing its integral cannot turn the inner hole into material.
#[test]
fn missing_outer_conic_area_never_promotes_a_hole_to_material() {
    use hyperpath::{
        CurveArrangementLoopRoleBlocker as Blocker, CurveArrangementLoopRoleClass as Role,
    };
    for policy in POLICIES {
        for (weight, complete) in [
            (Real::one(), true),
            (Real::one() + hidden_positive(), false),
        ] {
            let curves = [
                lens_cap(8, weight, policy),
                lens_cap(-8, Real::one(), policy),
                lens_cap(1, Real::one(), policy),
                lens_cap(-1, Real::one(), policy),
            ];
            let graph = arrange_rational_quadratic_beziers(
                &curves,
                &[vec![], vec![], vec![], vec![]],
                policy,
            )
            .unwrap()
            .cell_graph;
            assert_eq!(graph.edges.len(), 4);
            assert_eq!(graph.half_edges.len(), 8);
            let inner = graph
                .loop_roles
                .iter()
                .find(|role| graph.faces[role.face].signed_area_twice == rq(16, 3))
                .unwrap();
            assert_ne!(inner.class, Role::Material);
            if complete {
                assert_eq!(graph.faces.len(), 4);
                assert!(graph.unresolved_walks.is_empty());
                assert_eq!(inner.class, Role::Hole);
                assert_eq!(inner.containment_depth, Some(1));
            } else {
                check_faces(&graph, rq(16, 3));
                assert_eq!(
                    graph.unresolved_walks,
                    [
                        hyperpath::CurveArrangementUnresolvedWalk::Integral { half_edge: 0 },
                        hyperpath::CurveArrangementUnresolvedWalk::Integral { half_edge: 1 },
                    ]
                );
                for edge in 0..2 {
                    let next = graph.half_edges[edge].next.unwrap();
                    assert_eq!(graph.half_edges[next].edge, 1);
                    assert_eq!(graph.half_edges[next].next, Some(edge));
                }
                assert_eq!(inner.class, Role::Uncertain);
                assert_eq!(inner.blocker, Some(Blocker::Area));
                assert_eq!(inner.containment_depth, None);
                assert!(inner.representative.is_some());
            }
        }
    }
}

/// The middle lens still encloses the smallest one. Its proof survives
/// the unresolved outer integral, but one proved container cannot settle
/// the parity of a list that may be missing another.
#[test]
fn incomplete_conic_nesting_preserves_the_known_container() {
    use hyperpath::{
        CurveArrangementLoopRoleBlocker as Blocker, CurveArrangementLoopRoleClass as Role,
    };
    for policy in POLICIES {
        let curves = [8, -8, 3, -3, 1, -1].map(|r| {
            let weight = if r == 8 {
                Real::one() + hidden_positive()
            } else {
                Real::one()
            };
            lens_cap(r, weight, policy)
        });
        let graph = arrange_line_segments_with_rational_quadratic_beziers(&[], &curves, policy)
            .unwrap()
            .cell_graph;
        assert_eq!(graph.unresolved_walks.len(), 2);
        assert_eq!(graph.faces.len(), 4);
        assert_eq!(graph.loop_roles.len(), 4);
        let bounded = |area| {
            graph
                .loop_roles
                .iter()
                .find(|role| graph.faces[role.face].signed_area_twice == area)
                .unwrap()
        };
        let middle = bounded(r(48));
        let inner = bounded(rq(16, 3));
        assert!(middle.containers.is_empty());
        assert_eq!(inner.containers, [middle.face]);
        for role in [middle, inner] {
            assert_eq!(role.class, Role::Uncertain);
            assert_eq!(role.blocker, Some(Blocker::Area));
            assert_eq!(role.containment_depth, None);
            assert!(role.representative.is_some());
        }
        assert_eq!(
            graph
                .loop_roles
                .iter()
                .filter(|role| role.class == Role::Exterior)
                .count(),
            2
        );
    }
}

/// Each unit-weight conic traces the same straight edge as its polynomial
/// counterpart. The diagonals have length 2a for a = 2⁻³⁶⁰ + 2⁻²⁰⁴⁸.
/// The signs of the doubled areas ±4a² require finer precision than the
/// initial comparison. Replay both sums between 2⁻⁷¹⁸ and 2⁻⁷¹⁷ in magnitude.
#[test]
fn unresolved_walk_sign_retains_its_integral_and_is_not_a_vertex_failure() {
    use hyperlimit::{Escalation, RefinementNeed};
    use hyperpath::{BezierArrangementError, CurveArrangementUnresolvedWalk};
    use hyperreal::RealSign;
    for policy in POLICIES {
        let a = r(2).powi_i64(-360).unwrap() + hidden_positive();
        let point = |x, y| Point2::new(r(x) * a.clone(), r(1) + r(y) * a.clone());
        let points = [point(1, 0), point(0, 1), point(-1, 0), point(0, -1)];
        let mut conics = Vec::new();
        let mut polynomials = Vec::new();
        for i in 0..4 {
            let start = &points[i];
            let end = &points[(i + 1) % 4];
            conics.push(
                RationalQuadraticBezier::new(
                    start.clone(),
                    start.clone(),
                    end.clone(),
                    r(1),
                    policy,
                )
                .unwrap(),
            );
            polynomials.push(QuadraticBezier::new(
                start.clone(),
                start.clone(),
                end.clone(),
            ));
        }
        let cuts = [vec![], vec![], vec![], vec![]];
        let graph = arrange_rational_quadratic_beziers(&conics, &cuts, policy)
            .unwrap()
            .cell_graph;
        assert_eq!(graph.half_edges.len(), 8);
        assert!(graph.faces.is_empty());
        assert!(graph.loop_roles.is_empty());
        assert_eq!(graph.unresolved_walks.len(), 2);
        assert_eq!(
            arrange_quadratic_beziers(&polynomials, &cuts, policy).unwrap_err(),
            BezierArrangementError::UndecidableCellArea { edge: 0 }
        );
        let lower = r(2).powi_i64(-718).unwrap();
        for (i, walk) in graph.unresolved_walks.iter().enumerate() {
            let CurveArrangementUnresolvedWalk::Sign {
                half_edge,
                signed_area_twice,
                needed,
                stage,
            } = walk
            else {
                panic!("every edge has a polynomial integral")
            };
            assert_eq!(*half_edge, i);
            assert_eq!(*needed, RefinementNeed::RealRefinement);
            assert_eq!(*stage, Escalation::Undecided);
            let area = if i == 0 {
                signed_area_twice.clone()
            } else {
                -signed_area_twice.clone()
            };
            assert_eq!(
                (area.clone() - lower.clone()).refine_sign_until(-4096),
                Some(RealSign::Positive)
            );
            assert_eq!(
                (r(2) * lower.clone() - area).refine_sign_until(-1024),
                Some(RealSign::Positive)
            );
        }
    }
}

/// A chord cuts the conic only at the two parameter endpoints because
/// the remaining homogeneous residual is a nonzero multiple of t(1−t).
/// Enforce clipping to a finite segment and preserve both traversal orders.
#[test]
fn near_unit_conic_chords_retain_exact_endpoint_parameters() {
    use hyperpath::{
        LineRationalQuadraticBezierIntersectionClass as Class,
        intersect_line_rational_quadratic_bezier,
    };
    for policy in POLICIES {
        for slope in [0, 1] {
            let point = |x| p(x, slope * x);
            let cap = RationalQuadraticBezier::new(
                point(-8),
                p(0, 16),
                point(8),
                Real::one() + hidden_positive(),
                policy,
            )
            .unwrap();
            for (a, b, class, xs) in [
                (8, -8, Class::TwoPoints, &[-8, 8][..]),
                (-9, -8, Class::OnePoint, &[-8][..]),
                (8, 10, Class::OnePoint, &[8][..]),
                (-7, 7, Class::Disjoint, &[][..]),
            ] {
                let line = LinePathSegment::new(point(a), point(b), policy).unwrap();
                let report = intersect_line_rational_quadratic_bezier(&line, &cap, policy);
                assert_eq!(report.class, class, "slope {slope}, line {a} to {b}");
                assert_eq!(report.intersections.len(), xs.len());
                for (visit, &x) in report.intersections.iter().zip(xs) {
                    assert_eq!(visit.parameter, rq(x + 8, 16));
                    assert_eq!(visit.point, point(x));
                }
                assert!(report.support_overlap.is_none());
            }
        }
    }
}

/// For w = 1 ± 2⁻²⁰⁴⁸ the cap has its unique maximum at the midpoint.
/// Its height differs from 8 by ±8·2⁻²⁰⁴⁸/(1+w). Replay that difference
/// at higher precision without authorizing a face with an unresolved area.
#[test]
fn near_unit_conic_envelopes_preserve_weight_and_walk_blockers() {
    use hyperpath::{
        CurveArrangementUnresolvedWalk, LineRationalQuadraticBezierIntersectionClass,
        arrange_line_segments_with_mixed_beziers,
    };
    use hyperreal::RealSign;
    for policy in POLICIES {
        for side in [-1, 1] {
            let cap = lens_cap(8, Real::one() + r(side) * hidden_positive(), policy);
            let chord = LinePathSegment::new(p(8, 0), p(-8, 0), policy).unwrap();
            let mixed =
                arrange_line_segments_with_mixed_beziers(&[chord], &[], &[], &[cap], policy)
                    .unwrap();
            let envelope = &mixed.fragment_envelopes[0];
            assert_eq!(envelope.x_min, r(-8));
            assert_eq!(envelope.x_max, r(8));
            assert_eq!(envelope.y_min, r(0));
            let delta = r(side) * (&envelope.y_max - r(8));
            let unit = r(2).powi_i64(-2048).unwrap();
            assert_eq!(
                (delta.clone() - r(3) * &unit).refine_sign_until(-4096),
                Some(RealSign::Positive)
            );
            assert_eq!(
                (r(5) * unit - delta).refine_sign_until(-4096),
                Some(RealSign::Positive)
            );
            assert_eq!(
                mixed.rational_quadratic_events[0].class,
                LineRationalQuadraticBezierIntersectionClass::TwoPoints
            );
            let graph = mixed.cell_graph;
            assert_eq!(graph.edges.len(), 2);
            assert!(graph.faces.is_empty());
            assert!(graph.half_edges.iter().all(|edge| edge.next.is_some()));
            assert_eq!(graph.unresolved_walks.len(), 2);
            assert!(
                graph
                    .unresolved_walks
                    .iter()
                    .all(|walk| matches!(walk, CurveArrangementUnresolvedWalk::Integral { .. }))
            );
        }
    }
}

/// A returning conic with middle control 9 and weight 2 peaks at 6.
/// A segment starting at 7 misses even though the control hull reaches
/// it. Touching the peak or crossing it must never pass that gap test.
#[test]
fn reversing_conic_separation_uses_the_weighted_image() {
    use hyperpath::{
        LineRationalQuadraticBezierIntersectionClass as Class,
        intersect_line_rational_quadratic_bezier,
    };
    for policy in POLICIES {
        for (dx, dy) in [(1_i64, 0_i64), (0, -1), (1, 1), (-1, 2)] {
            let point = |x: i64| p(dx * x, dy * x);
            let conic =
                RationalQuadraticBezier::new(point(0), point(9), point(0), r(2), policy).unwrap();
            for (lo, hi, expected) in [
                (7, 8, Class::Disjoint),
                (-1, -3, Class::Disjoint),
                (6, 8, Class::Unknown),
                (5, 8, Class::Unknown),
            ] {
                for (a, b) in [(lo, hi), (hi, lo)] {
                    let line = LinePathSegment::new(point(a), point(b), policy).unwrap();
                    let report = intersect_line_rational_quadratic_bezier(&line, &conic, policy);
                    assert_eq!(report.class, expected, "axes {dx},{dy} interval {a},{b}");
                    assert!(report.intersections.is_empty());
                    if dx == 0 || dy == 0 {
                        assert_eq!(
                            report.support_overlap.unwrap().inverse_boundary_roots.len(),
                            2
                        );
                    } else {
                        assert!(report.support_overlap.is_none());
                    }
                }
            }
        }
    }
}

/// Polynomial and unit-weight rational representations of the same
/// quadratic must agree on separated reversals and exact chord visits.
#[test]
fn polynomial_conic_identity_survives_line_contacts() {
    use hyperpath::{
        LineRationalQuadraticBezierIntersectionClass as Class,
        intersect_line_rational_quadratic_bezier,
    };
    for policy in POLICIES {
        for slope in [0, -1] {
            let point = |x| p(x, slope * x);
            let line = LinePathSegment::new(point(6), point(5), policy).unwrap();
            let control = Point2::new(r(3), r(10) + hidden_positive());
            for (start, middle, end, expected, rational) in [
                (
                    point(0),
                    point(8),
                    point(0),
                    Contact::Disjoint,
                    Class::Disjoint,
                ),
                (
                    point(5),
                    control,
                    point(6),
                    Contact::TwoPoints,
                    Class::TwoPoints,
                ),
            ] {
                let polynomial = QuadraticBezier::new(start.clone(), middle.clone(), end.clone());
                let conic = RationalQuadraticBezier::new(start, middle, end, r(1), policy).unwrap();
                let q = intersect_line_quadratic_bezier(&line, &polynomial, policy);
                let c = intersect_line_rational_quadratic_bezier(&line, &conic, policy);
                assert_eq!(q.class, expected);
                assert_eq!(c.class, rational);
                if expected == Contact::Disjoint {
                    assert!(q.intersections.is_empty() && c.intersections.is_empty());
                } else {
                    assert_eq!(q.intersections.len(), 2);
                    assert_eq!(c.intersections.len(), 2);
                    for (index, x) in [5, 6].into_iter().enumerate() {
                        assert_eq!(q.intersections[index].point, point(x));
                        assert_eq!(q.intersections[index].parameter, r(x - 5));
                        assert_eq!(c.intersections[index].point, point(x));
                        assert_eq!(c.intersections[index].parameter, r(x - 5));
                    }
                }
            }
        }
    }
}

/// The stationary value of 24t−16t² is 9. Increasing the middle
/// weight by ε raises it by at least the gain at t = 3/4, namely
/// (9ε/8)/(1+3ε/8), and by at most 6ε over the original maximum.
/// Transposition exchanges the axis needing a positive ratio root.
#[test]
fn asymmetric_conic_envelope_preserves_an_interior_extremum() {
    use hyperpath::arrange_line_segments_with_mixed_beziers;
    use hyperreal::RealSign;
    for policy in POLICIES {
        for transpose in [false, true] {
            let xy = |x, y| if transpose { p(y, x) } else { p(x, y) };
            let curve = RationalQuadraticBezier::new(
                xy(0, 0),
                xy(2, 12),
                xy(4, 8),
                Real::one() + hidden_positive(),
                policy,
            )
            .unwrap();
            let mixed =
                arrange_line_segments_with_mixed_beziers(&[], &[], &[], &[curve], policy).unwrap();
            let envelope = &mixed.fragment_envelopes[0];
            let (max, other) = if transpose {
                (&envelope.x_max, &envelope.y_max)
            } else {
                (&envelope.y_max, &envelope.x_max)
            };
            assert_eq!(*other, r(4));
            assert_eq!(envelope.x_min, r(0));
            assert_eq!(envelope.y_min, r(0));
            let delta = max - r(9);
            let unit = r(2).powi_i64(-2048).unwrap();
            assert_eq!(
                (delta.clone() - &unit).refine_sign_until(-4096),
                Some(RealSign::Positive)
            );
            assert_eq!(
                (r(7) * unit - delta).refine_sign_until(-4096),
                Some(RealSign::Positive)
            );
        }
    }
}

/// A proved gap permits incidence without synthetic cuts. Moving the
/// near endpoint to an unresolved distance from the peak restores the
/// unknown event, even with terminal approximation enabled.
#[test]
fn conic_gap_certification_survives_mixed_scheduling() {
    use hyperpath::{
        LineRationalQuadraticBezierIntersectionClass as Class,
        arrange_line_segments_with_mixed_beziers,
    };
    for policy in POLICIES {
        for (lo, expected) in [
            (r(7), Class::Disjoint),
            (r(6) + hidden_positive(), Class::Unknown),
            (r(6) - hidden_positive(), Class::Unknown),
        ] {
            let conic =
                RationalQuadraticBezier::new(p(0, 0), p(9, 0), p(0, 0), r(2), policy).unwrap();
            let line = LinePathSegment::new(Point2::new(lo, r(0)), p(8, 0), policy).unwrap();
            let report =
                arrange_line_segments_with_mixed_beziers(&[line], &[], &[], &[conic], policy)
                    .unwrap();
            let event = &report.rational_quadratic_events[0];
            assert_eq!(event.class, expected);
            assert!(event.intersection.intersections.is_empty());
            assert_eq!(
                event
                    .intersection
                    .support_overlap
                    .as_ref()
                    .unwrap()
                    .inverse_boundary_roots
                    .len(),
                2
            );
            assert_eq!(report.line_fragments.len(), 1);
            assert_eq!(report.fragment_envelopes[0].x_max, r(6));
            assert!(report.cell_graph.faces.is_empty());
            assert!(
                report
                    .cell_graph
                    .half_edges
                    .iter()
                    .all(|edge| edge.next.is_some() == (expected == Class::Disjoint))
            );
        }
    }
}

/// Two quadratic caps meet at both ends of a common chord. The polynomial
/// lens has height 2(1−x²) on [−1,1]. A weight too close to one to decide
/// the integral must still leave the same linked walks and both blockers.
#[test]
fn mixed_caps_retain_both_endpoint_contacts() {
    use hyperpath::{
        Axis, CurveArrangementUnresolvedWalk,
        MixedCurveEndpointTangentClass::{Clockwise, CounterClockwise},
        MixedCurveFragmentSeparationClass::QuadraticBoundary,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        for (scale, weight, complete) in [
            (1, r(1), true),
            (1, r(1) + hidden_positive(), false),
            (8, r(1) + hidden_positive(), false),
        ] {
            let caps = [
                lens_cap(scale, weight, policy),
                lens_cap(-scale, r(1), policy),
            ];
            let report = mixed(&[], &[], &[], &caps, policy).unwrap();
            assert_eq!(report.fragment_separations.len(), 1);
            let pair = &report.fragment_separations[0];
            assert_eq!(
                pair.class,
                QuadraticBoundary {
                    axis: Axis::Y,
                    turns: [[None, Some(Clockwise)], [Some(CounterClockwise), None]]
                }
            );
            assert_eq!(
                (
                    pair.left_endpoint,
                    pair.right_endpoint,
                    pair.endpoint_tangent_class
                ),
                (None, None, None)
            );
            let graph = &report.cell_graph;
            assert_eq!(graph.vertices.len(), 2);
            assert_eq!(graph.edges.len(), 2);
            assert_eq!(graph.half_edges.len(), 4);
            for (i, half) in graph.half_edges.iter().enumerate() {
                let next = &graph.half_edges[half.next.unwrap()];
                assert_ne!(next.edge, half.edge);
                assert_eq!(next.from, half.to);
                assert_eq!(next.next, Some(i));
            }
            if complete {
                check_faces(graph, rq(16, 3));
                assert!(graph.unresolved_walks.is_empty());
            } else {
                assert!(graph.faces.is_empty());
                assert_eq!(
                    graph.unresolved_walks,
                    [
                        CurveArrangementUnresolvedWalk::Integral { half_edge: 0 },
                        CurveArrangementUnresolvedWalk::Integral { half_edge: 1 },
                    ]
                );
            }
        }
    }
}

/// Stationary starts on a translated diamond. Adjacent boxes share a
/// side, opposite boxes touch at the unvisited center. Replaying all six
/// pairs must preserve both directed cycles even at unresolved area.
#[test]
fn mixed_stationary_diamond_distinguishes_box_and_curve_contacts() {
    use hyperpath::{
        Axis, CurveArrangementUnresolvedWalk,
        MixedCurveEndpointTangentClass::{Clockwise, CounterClockwise},
        MixedCurveFragmentSeparationClass::QuadraticBoundary,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    use hyperreal::RealSign;
    for policy in POLICIES {
        for k in [200, 360] {
            let a = r(2).powi_i64(-k).unwrap() + hidden_positive();
            let point = |x, y| Point2::new(r(x) * a.clone(), r(1) + r(y) * a.clone());
            let points = [point(1, 0), point(0, 1), point(-1, 0), point(0, -1)];
            let curves = [0, 1, 2, 3].map(|i| {
                RationalQuadraticBezier::new(
                    points[i].clone(),
                    points[i].clone(),
                    points[(i + 1) % 4].clone(),
                    r(1),
                    policy,
                )
                .unwrap()
            });
            let report = mixed(&[], &[], &[], &curves, policy).unwrap();
            assert_eq!(report.fragment_separations.len(), 6);
            let next = [[None, None], [Some(Clockwise), None]];
            let prev = [[None, Some(CounterClockwise)], [None, None]];
            let disjoint = [[None; 2]; 2];
            use hyperpath::MixedCurveFragmentRef::RationalQuadratic as Edge;
            for (pair, (i, j, axis, turns)) in report.fragment_separations.iter().zip([
                (0, 1, Axis::X, next),
                (0, 2, Axis::X, disjoint),
                (0, 3, Axis::Y, prev),
                (1, 2, Axis::Y, next),
                (1, 3, Axis::X, disjoint),
                (2, 3, Axis::X, next),
            ]) {
                assert_eq!((pair.left, pair.right), (Edge(i), Edge(j)));
                assert_eq!(pair.class, QuadraticBoundary { axis, turns });
            }
            let graph = &report.cell_graph;
            assert_eq!(graph.vertices.len(), 4);
            assert_eq!(graph.edges.len(), 4);
            assert_eq!(graph.half_edges.len(), 8);
            for (i, half) in graph.half_edges.iter().enumerate() {
                let next = &graph.half_edges[half.next.unwrap()];
                assert_eq!(next.from, half.to);
                assert_eq!(next.edge, (half.edge + if i % 2 == 0 { 1 } else { 3 }) % 4);
            }
            let lower = r(2).powi_i64(2 - 2 * k).unwrap();
            let check = |area: Real| {
                assert_eq!(
                    (area.clone() - lower.clone()).refine_sign_until(-4096),
                    Some(RealSign::Positive)
                );
                assert_eq!(
                    (r(2) * lower.clone() - area).refine_sign_until(-1024),
                    Some(RealSign::Positive)
                );
            };
            if k == 200 {
                assert!(graph.unresolved_walks.is_empty());
                assert_eq!(graph.faces.len(), 2);
                for face in &graph.faces {
                    check(if face.class == Face::Bounded {
                        face.signed_area_twice.clone()
                    } else {
                        -face.signed_area_twice.clone()
                    });
                }
            } else {
                assert!(graph.faces.is_empty());
                assert_eq!(graph.unresolved_walks.len(), 2);
                for (i, walk) in graph.unresolved_walks.iter().enumerate() {
                    let CurveArrangementUnresolvedWalk::Sign {
                        half_edge,
                        signed_area_twice,
                        ..
                    } = walk
                    else {
                        panic!("expected an unresolved sign")
                    };
                    assert_eq!(*half_edge, i);
                    check(if i == 0 {
                        signed_area_twice.clone()
                    } else {
                        -signed_area_twice.clone()
                    });
                }
            }
        }
    }
}

/// Reversing one cap puts both contacts on the diagonal of the
/// endpoint matrix. The polynomial and homogeneous spans still enclose
/// the same lens with opposite directed walks.
#[test]
fn mixed_reversed_cap_preserves_both_turns() {
    use hyperpath::{
        Axis,
        MixedCurveEndpointTangentClass::{Clockwise, CounterClockwise},
        MixedCurveFragmentSeparationClass::QuadraticBoundary,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let top = QuadraticBezier::new(p(1, 0), p(0, 2), p(-1, 0));
        let bottom = lens_cap(-1, r(1), policy);
        let report = mixed(&[], &[top], &[], &[bottom], policy).unwrap();
        assert_eq!(
            report.fragment_separations[0].class,
            QuadraticBoundary {
                axis: Axis::Y,
                turns: [[Some(CounterClockwise), None], [None, Some(Clockwise)]]
            }
        );
        check_faces(&report.cell_graph, rq(16, 3));
    }
}

/// A double root at the interior midpoint and a whole coincident
/// interval both defeat endpoint enumeration, even with exact boxes.
#[test]
fn mixed_quadratic_boundary_excludes_interior_contacts() {
    use hyperpath::{
        LineMixedBezierArrangementError::UnsupportedCurveCurveInteraction,
        MixedCurveFragmentRef::Quadratic as Q, arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        for pair in [
            [
                QuadraticBezier::new(p(-2, 1), p(0, -1), p(2, 1)),
                QuadraticBezier::new(p(2, -1), p(0, 1), p(-2, -1)),
            ],
            [
                QuadraticBezier::new(p(0, 0), p(0, 1), p(0, 2)),
                QuadraticBezier::new(p(0, 3), p(0, 2), p(0, 1)),
            ],
        ] {
            assert_eq!(
                mixed(&[], &pair, &[], &[], policy).unwrap_err(),
                UnsupportedCurveCurveInteraction {
                    left: Q(0),
                    right: Q(1)
                }
            );
        }
    }
}

/// Both determinant products are negative. Their difference depends
/// on the hidden perturbation and cannot be inferred from their signs.
#[test]
fn mixed_quadratic_boundary_preserves_undecided_turn() {
    use hyperpath::{
        LineMixedBezierArrangementError::UndecidablePointEquality,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let pair = [
            QuadraticBezier::new(p(0, 0), p(-1, -1), p(-2, -2)),
            QuadraticBezier::new(
                p(0, 0),
                Point2::new(r(1), r(1) + hidden_positive()),
                p(2, -1),
            ),
        ];
        assert_eq!(
            mixed(&[], &pair, &[], &[], policy).unwrap_err(),
            UndecidablePointEquality
        );
    }
}

/// At t = 1/2 each homogeneous denominator is 2. The vertical
/// bisector cuts the two caps at y = ±3/2. After subdivision each
/// half meets just one half of the opposite cap, at a chord end.
#[test]
fn mixed_quadratic_boundary_uses_restricted_weights() {
    use hyperpath::{
        MixedCurveFragmentSeparationClass::{QuadraticBoundary, SameSourceSibling},
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let caps = [lens_cap(1, r(3), policy), lens_cap(-1, r(3), policy)];
        let cut = LinePathSegment::new(p(0, -2), p(0, 2), policy).unwrap();
        let report = mixed(&[cut], &[], &[], &caps, policy).unwrap();
        assert_eq!(report.line_fragments.len(), 3);
        assert_eq!(report.rational_quadratic_fragments.len(), 4);
        assert_eq!(report.fragment_separations.len(), 6);
        let counts: Vec<_> = report
            .fragment_separations
            .iter()
            .map(|pair| match pair.class {
                SameSourceSibling => None,
                QuadraticBoundary { turns, .. } => {
                    Some(turns.into_iter().flatten().flatten().count())
                }
                other => panic!("unexpected {other:?}"),
            })
            .collect();
        assert_eq!(counts, [None, Some(0), Some(1), Some(1), Some(0), None]);
        let graph = &report.cell_graph;
        assert_eq!(graph.vertices.len(), 6);
        for y in [-3, 3] {
            let point = Point2::new(r(0), rq(y, 2));
            let vertex = graph.vertices.iter().find(|v| v.point == point).unwrap();
            assert_eq!(vertex.outgoing_half_edges.len(), 4);
        }
        assert_eq!(graph.edges.len(), 7);
        assert!(graph.half_edges.iter().all(|edge| edge.next.is_some()));
    }
}

/// Each arc leaves and returns to the origin. The two visits on
/// either arc have the same outgoing ray but distinct parameter indices.
/// Splitting at both turning points exposes all four graph departures.
#[test]
fn mixed_quadratic_boundary_retains_repeated_visits() {
    use hyperpath::{
        Axis, MixedCurveEndpointTangentClass::Clockwise,
        MixedCurveFragmentSeparationClass::QuadraticBoundary,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let pair = [2, -2].map(|y| QuadraticBezier::new(p(0, 0), p(2, y), p(0, 0)));
        let report = mixed(&[], &pair, &[], &[], policy).unwrap();
        assert_eq!(
            report.fragment_separations[0].class,
            QuadraticBoundary {
                axis: Axis::Y,
                turns: [[Some(Clockwise); 2]; 2]
            }
        );
        assert_eq!(report.cell_graph.vertices.len(), 1);
        assert_eq!(report.quadratic_fragments.len(), 2);
        assert!(report.cell_graph.edges.is_empty());
        assert_eq!(report.fragment_envelopes.len(), 2);
        for (envelope, y) in report.fragment_envelopes.iter().zip([1, -1]) {
            assert_eq!(envelope.x_max, r(1));
            assert_eq!(envelope.y_min, r(y.min(0)));
            assert_eq!(envelope.y_max, r(y.max(0)));
        }
        let cut = LinePathSegment::new(p(1, -2), p(1, 2), policy).unwrap();
        let split = mixed(&[cut], &pair, &[], &[], policy).unwrap();
        assert_eq!(split.quadratic_fragments.len(), 4);
        let origin = split
            .cell_graph
            .vertices
            .iter()
            .find(|v| v.point == p(0, 0))
            .unwrap();
        assert_eq!(origin.outgoing_half_edges.len(), 4);
    }
}

/// Keep the gap and corner exits ahead of the new shared-side test.
/// These integer inputs require only exact rational scalar comparisons.
#[cfg(feature = "dispatch-trace")]
#[test]
fn mixed_quadratic_boundary_preserves_early_exits() {
    use hyperpath::arrange_line_segments_with_mixed_beziers as mixed;
    use hyperreal::dispatch_trace;
    for policy in POLICIES {
        for (x, y, count) in [(5, 2, 33), (4, -2, 54), (4, 2, 64)] {
            let pair = [
                QuadraticBezier::new(p(0, 0), p(2, 2), p(4, 0)),
                QuadraticBezier::new(p(x, 0), p(x + 2, y), p(x + 4, 0)),
            ];
            dispatch_trace::reset();
            let report =
                dispatch_trace::with_recording(|| mixed(&[], &pair, &[], &[], policy)).unwrap();
            assert_eq!(report.fragment_separations.len(), 1);
            let trace = dispatch_trace::take_trace();
            let comparisons: Vec<_> = trace
                .dispatch
                .iter()
                .filter(|row| row.layer == "hyperlimit" && row.operation == "compare_reals")
                .map(|row| (row.path, row.count))
                .collect();
            assert_eq!(comparisons, [("exact-rational", count)]);
            assert_eq!(trace.correlation_summary().approximation_events, 0);
        }
    }
}

/// Two cubic loops touch only at the origin. Their outgoing rays
/// are west and south versus east and north. The two cross-axis
/// pairs have opposite turns. Each bounded walk encloses 27/20.
#[test]
fn mixed_closed_corners_retain_all_four_turns() {
    use hyperpath::{
        MixedCurveEndpointRelation::Contact,
        MixedCurveEndpointTangentClass::{Clockwise, Collinear, CounterClockwise},
        MixedCurveFragmentSeparationClass::RepeatedCorner,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let loops = [
            CubicBezier::new(p(0, 0), p(-3, 0), p(0, -3), p(0, 0)),
            CubicBezier::new(p(0, 0), p(3, 0), p(0, 3), p(0, 0)),
        ];
        let report = mixed(&[], &[], &loops, &[], policy).unwrap();
        assert_eq!(report.fragment_separations.len(), 1);
        let graph = &report.cell_graph;
        assert_eq!(graph.vertices.len(), 1);
        assert_eq!(graph.vertices[0].outgoing_half_edges.len(), 4);
        assert_eq!(graph.faces.len(), 3);
        for face in &graph.faces {
            let (count, area) = if face.class == Face::Bounded {
                (1, rq(27, 10))
            } else {
                (2, rq(-27, 5))
            };
            assert_eq!(face.half_edges.len(), count);
            assert_eq!(face.signed_area_twice, area);
        }
        let pair = &report.fragment_separations[0];
        let relations = [
            [Contact(Collinear), Contact(Clockwise)],
            [Contact(CounterClockwise), Contact(Collinear)],
        ];
        assert_eq!(pair.class, RepeatedCorner { relations });
        assert_eq!(pair.endpoint_relations(), Some(relations));
        assert_eq!(pair.endpoint_tangent_class, Some(Collinear));
    }
}

/// One cubic ray is nearly antiparallel to the quadratic. The
/// other is horizontal and has a certified positive turn. The graph
/// orders the rays by half-plane and retains both walks in either order.
#[test]
fn mixed_closed_corners_preserve_uncertainty_on_reversal() {
    use hyperpath::{
        MixedCurveEndpointRelation::{Contact, Distinct, UndecidableTurn},
        MixedCurveEndpointTangentClass::CounterClockwise,
        MixedCurveFragmentEndpoint::{End, Start},
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        for reverse in [false, true] {
            let q = QuadraticBezier::new(
                p(0, 0),
                Point2::new(r(-1), -r(1) - hidden_positive()),
                p(-2, -3),
            );
            let (a, b) = if reverse {
                (p(1, 1), p(1, 0))
            } else {
                (p(1, 0), p(1, 1))
            };
            let c = CubicBezier::new(p(0, 0), a, b, p(0, 0));
            let report = mixed(&[], &[q], &[c], &[], policy).unwrap();
            check_faces(&report.cell_graph, rq(3, 10));
            let pair = &report.fragment_separations[0];
            let mut first = [Contact(CounterClockwise), UndecidableTurn];
            if reverse {
                first.reverse();
            }
            assert_eq!(pair.endpoint_relations(), Some([first, [Distinct; 2]]));
            assert_eq!(pair.left_endpoint, Some(Start));
            assert_eq!(pair.right_endpoint, Some(if reverse { End } else { Start }));
            assert_eq!(pair.endpoint_tangent_class, Some(CounterClockwise));
        }
    }
}

/// A retraced diagonal has two parameter visits but no graph edge.
/// Its two turns against the north and east departures of a cubic
/// remain available for replay at the common vertex.
#[test]
fn mixed_closed_corners_keep_retraced_visits_outside_the_cell_graph() {
    use hyperpath::{
        MixedCurveEndpointRelation::Contact,
        MixedCurveEndpointTangentClass::{Clockwise, CounterClockwise},
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let q = QuadraticBezier::new(p(0, 0), p(-1, -1), p(0, 0));
        let c = CubicBezier::new(p(0, 0), p(3, 0), p(0, 3), p(0, 0));
        let report = mixed(&[], &[q], &[c], &[], policy).unwrap();
        let expected = [Contact(CounterClockwise), Contact(Clockwise)];
        assert_eq!(
            report.fragment_separations[0].endpoint_relations(),
            Some([expected; 2])
        );
        assert_eq!(report.cell_graph.edges.len(), 1);
        check_faces(&report.cell_graph, rq(27, 10));
    }
}

/// Both departures along the returning diagonal have the same
/// unresolved determinant. Position alone cannot supply a turn.
#[test]
fn mixed_closed_corners_require_a_certified_turn() {
    use hyperpath::{
        LineMixedBezierArrangementError::UndecidablePointEquality,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let q = QuadraticBezier::new(
            p(0, 0),
            Point2::new(r(-1), -r(1) - hidden_positive()),
            p(-2, -3),
        );
        let c = CubicBezier::new(p(0, 0), p(1, 1), p(1, 1), p(0, 0));
        assert_eq!(
            mixed(&[], &[q], &[c], &[], policy).unwrap_err(),
            UndecidablePointEquality
        );
    }
}

/// A single contact at end/start, an axis gap, two chord endpoints
/// and same-source fragments have distinct evidence. Only the last
/// case makes no assertion about endpoint incidence.
#[test]
fn mixed_endpoint_relations_cover_ordinary_separations() {
    use hyperpath::{
        MixedCurveEndpointRelation::{Contact, Distinct},
        MixedCurveEndpointTangentClass::{Clockwise, Collinear, CounterClockwise},
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let q = QuadraticBezier::new(p(0, 0), p(2, 2), p(4, 0));
        let pair = [q.clone(), QuadraticBezier::new(p(4, 0), p(6, -2), p(8, 0))];
        let report = mixed(&[], &pair, &[], &[], policy).unwrap();
        let mut corner = report.fragment_separations[0].clone();
        assert_eq!(
            corner.endpoint_relations(),
            Some([[Distinct; 2], [Contact(Collinear), Distinct]])
        );
        corner.left_endpoint = None;
        assert_eq!(corner.endpoint_relations(), None);
        let gap = [q.clone(), QuadraticBezier::new(p(5, 0), p(6, 2), p(8, 0))];
        let report = mixed(&[], &gap, &[], &[], policy).unwrap();
        assert_eq!(
            report.fragment_separations[0].endpoint_relations(),
            Some([[Distinct; 2]; 2])
        );
        let caps = [lens_cap(1, r(1), policy), lens_cap(-1, r(1), policy)];
        let report = mixed(&[], &[], &[], &caps, policy).unwrap();
        assert_eq!(
            report.fragment_separations[0].endpoint_relations(),
            Some([
                [Distinct, Contact(Clockwise)],
                [Contact(CounterClockwise), Distinct]
            ])
        );
        let cut = LinePathSegment::new(p(2, -1), p(2, 2), policy).unwrap();
        let report = mixed(&[cut], &[q], &[], &[], policy).unwrap();
        assert_eq!(report.fragment_separations[0].endpoint_relations(), None);
    }
}

/// A conic ending at the origin has a stationary endpoint when its
/// middle weight vanishes. Its outgoing chord points southwest.
/// The returning cubic supplies two separate left visits.
#[test]
fn mixed_closed_corners_use_stationary_conic_direction_at_end() {
    use hyperpath::{
        MixedCurveEndpointRelation::{Contact, Distinct},
        MixedCurveEndpointTangentClass::{Clockwise, CounterClockwise},
        MixedCurveFragmentEndpoint::{End, Start},
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let c = CubicBezier::new(p(0, 0), p(3, 0), p(0, 3), p(0, 0));
        let w = RationalQuadraticBezier::new(p(-2, -2), p(17, 23), p(0, 0), r(0), policy).unwrap();
        let report = mixed(&[], &[], &[c], &[w], policy).unwrap();
        let pair = &report.fragment_separations[0];
        assert_eq!(
            pair.endpoint_relations(),
            Some([
                [Distinct, Contact(Clockwise)],
                [Distinct, Contact(CounterClockwise)]
            ])
        );
        assert_eq!(
            (pair.left_endpoint, pair.right_endpoint),
            (Some(Start), Some(End))
        );
        check_faces(&report.cell_graph, rq(27, 10));
    }
}

/// Bisect the first of two arches in every family. Fragment 1
/// belongs to input 0 and fragment 2 belongs to input 1. Identical
/// numeric indices in different families never establish siblings.
#[test]
fn mixed_endpoint_relations_keep_source_indices_after_splitting() {
    use hyperpath::{
        ArcDirection, ExplicitCircularArc, MixedCurveEndpointRelation::Distinct,
        MixedCurveFragmentRef as F, MixedCurveFragmentSeparationClass as Class,
        MixedCurveSourceRef as S, arrange_line_segments_with_mixed_curves as mixed,
    };
    for policy in POLICIES {
        let cuts =
            [0, 20, 40, 60].map(|x| LinePathSegment::new(p(x, -1), p(x, 5), policy).unwrap());
        let arcs = [0, 10].map(|x| {
            ExplicitCircularArc::new(
                p(x, 0),
                r(3),
                p(x - 3, 0),
                p(x + 3, 0),
                ArcDirection::Cw,
                policy,
            )
            .unwrap()
        });
        let qs = [20, 30].map(|x| QuadraticBezier::new(p(x - 3, 0), p(x, 4), p(x + 3, 0)));
        let cs =
            [40, 50].map(|x| CubicBezier::new(p(x - 3, 0), p(x - 1, 4), p(x + 1, 4), p(x + 3, 0)));
        let ws = [60, 70].map(|x| {
            RationalQuadraticBezier::new(p(x - 3, 0), p(x, 4), p(x + 3, 0), r(1), policy).unwrap()
        });
        let report = mixed(&cuts, &arcs, &qs, &cs, &ws, policy).unwrap();
        let mut expected = Vec::new();
        for (fragment, source) in [
            (
                F::ExplicitArc as fn(usize) -> F,
                S::ExplicitArc as fn(usize) -> S,
            ),
            (F::Quadratic, S::Quadratic),
            (F::Cubic, S::Cubic),
            (F::RationalQuadratic, S::RationalQuadratic),
        ] {
            expected.extend([
                (fragment(0), source(0)),
                (fragment(1), source(0)),
                (fragment(2), source(1)),
            ]);
        }
        assert_eq!(
            report
                .fragment_envelopes
                .iter()
                .map(|e| (e.fragment, e.source))
                .collect::<Vec<_>>(),
            expected
        );
        let mut pairs = report.fragment_separations.iter();
        for (i, &left) in expected.iter().enumerate() {
            for &right in &expected[i + 1..] {
                let pair = pairs.next().unwrap();
                assert_eq!((pair.left, pair.left_source), left);
                assert_eq!((pair.right, pair.right_source), right);
                if left.1 == right.1 {
                    assert_eq!(pair.class, Class::SameSourceSibling);
                    assert_eq!(pair.endpoint_relations(), None);
                } else {
                    assert_eq!(pair.class, Class::LeftBeforeRightX);
                    assert_eq!(pair.endpoint_relations(), Some([[Distinct; 2]; 2]));
                }
            }
        }
        assert!(pairs.next().is_none());
    }
}

/// The four corner turns require three more determinants than the
/// single witness. Endpoint identity comes from the box construction,
/// so point equality still has the original four x and eleven xy calls.
#[cfg(feature = "dispatch-trace")]
#[test]
fn mixed_closed_corners_reuse_endpoint_identity() {
    use hyperpath::arrange_line_segments_with_mixed_beziers as mixed;
    use hyperreal::dispatch_trace;
    let loops = [
        CubicBezier::new(p(0, 0), p(-3, 0), p(0, -3), p(0, 0)),
        CubicBezier::new(p(0, 0), p(3, 0), p(0, 3), p(0, 0)),
    ];
    for policy in POLICIES {
        dispatch_trace::reset();
        let report =
            dispatch_trace::with_recording(|| mixed(&[], &[], &loops, &[], policy)).unwrap();
        assert_eq!(report.cell_graph.faces.len(), 3);
        let trace = dispatch_trace::take_trace();
        let comparisons: Vec<_> = trace
            .dispatch
            .iter()
            .filter(|row| {
                row.layer == "hyperlimit"
                    && matches!(row.operation, "compare_reals" | "point2_equal")
            })
            .map(|row| (row.operation, row.path, row.count))
            .collect();
        assert_eq!(
            comparisons,
            [
                ("compare_reals", "exact-rational", 2754),
                ("point2_equal", "exact-rational-x", 4),
                ("point2_equal", "exact-rational-xy", 11)
            ]
        );
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }
}

/// The scalar image is 3t(bt−a)². The excursion peaks at a/(3b)
/// and returns to zero at a/b. The endpoint can lie above, on or
/// below that peak. In each case coincident traversals must share
/// the same vertex partition even after reversing the cubic.
#[test]
fn mixed_stationary_returns_partition_the_retraced_corner() {
    use hyperpath::{
        MixedCurveFragmentRef as Fragment, MixedCurveFragmentSeparationClass as Class,
        MixedCurveSourceRef as Source, arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        for (a, b) in [(1, 2), (3, 4), (4, 5)] {
            for reverse in [false, true] {
                let controls = [0, a * a, -2 * a * (b - a), 3 * (b - a) * (b - a)].map(|x| p(x, x));
                let [start, u, v, end] = controls;
                let curve = if reverse {
                    CubicBezier::new(end, v, u, start)
                } else {
                    CubicBezier::new(start, u, v, end)
                };
                let q = QuadraticBezier::new(p(-2, -1), p(-1, 0), p(0, 0));
                let report = mixed(&[], &[q], &[curve], &[], policy).unwrap();
                let mut visits = match (a, b) {
                    (1, 2) => vec![
                        (r(0), r(0)),
                        (rq(1, 6), rq(2, 9)),
                        (rq(1, 2), r(0)),
                        (rq(2, 3), rq(2, 9)),
                        (r(1), r(3)),
                    ],
                    (3, 4) => vec![
                        (r(0), r(0)),
                        (rq(1, 4), r(3)),
                        (rq(3, 4), r(0)),
                        (r(1), r(3)),
                    ],
                    _ => {
                        let root = r(5).sqrt().unwrap();
                        vec![
                            (r(0), r(0)),
                            ((r(3) - root.clone()) * rq(1, 10), r(3)),
                            (rq(4, 15), rq(256, 45)),
                            ((r(3) + root) * rq(1, 10), r(3)),
                            (rq(4, 5), r(0)),
                            (r(1), r(3)),
                        ]
                    }
                };
                if reverse {
                    visits.reverse();
                    for (t, _) in &mut visits {
                        *t = r(1) - t.clone();
                    }
                }
                assert_eq!(report.cubic_fragments.len(), visits.len() - 1);
                for (i, span) in report.cubic_fragments.iter().enumerate() {
                    assert_eq!(span.source_curve, 0);
                    for (k, bp, point) in [
                        (i, &span.start, span.curve.start()),
                        (i + 1, &span.end, span.curve.end()),
                    ] {
                        let (t, x) = &visits[k];
                        assert_eq!(bp.curve, 0);
                        assert_eq!(
                            hyperlimit::compare_reals(&bp.parameter, t, PredicatePolicy::STRICT)
                                .value(),
                            Some(std::cmp::Ordering::Equal)
                        );
                        let u = if reverse {
                            r(1) - &bp.parameter
                        } else {
                            bp.parameter.clone()
                        };
                        let factor = r(b) * &u - r(a);
                        let image = r(3) * u * &factor * factor;
                        assert_eq!(
                            hyperlimit::compare_reals(&image, x, PredicatePolicy::STRICT).value(),
                            Some(std::cmp::Ordering::Equal)
                        );
                        assert_eq!(bp.point, Point2::new(x.clone(), x.clone()));
                        assert_eq!(&bp.point, point);
                    }
                    let envelope = &report.fragment_envelopes[i + 1];
                    assert_eq!(envelope.fragment, Fragment::Cubic(i));
                    assert_eq!(envelope.source, Source::Cubic(0));
                    let (lo, hi) = if real_order(&visits[i].1, &(visits[i + 1].1)).is_lt() {
                        (&visits[i].1, &visits[i + 1].1)
                    } else {
                        (&visits[i + 1].1, &visits[i].1)
                    };
                    assert_eq!(
                        (
                            &envelope.x_min,
                            &envelope.y_min,
                            &envelope.x_max,
                            &envelope.y_max
                        ),
                        (lo, lo, hi, hi)
                    );
                }
                let graph = &report.cell_graph;
                assert_eq!(graph.edges.len(), visits.len());
                assert_eq!(graph.vertices.len(), if a == 3 { 3 } else { 4 });
                let origin = graph.vertices.iter().find(|v| v.point == p(0, 0)).unwrap();
                assert_eq!(origin.outgoing_half_edges.len(), 4);
                assert_eq!(
                    report
                        .fragment_separations
                        .iter()
                        .filter(|s| s.class == Class::EndpointContact)
                        .count(),
                    3
                );
                assert!(graph.half_edges.iter().all(|e| e.next.is_some()));
                assert!(graph.faces.is_empty());
                assert!(graph.unresolved_walks.is_empty());
            }
        }
    }
}

/// The vertical cut at x=9/16 selects t=3/4 after the return.
/// Local extrema and inverse visits on the restricted cubic must
/// map back to the unsplit chart without disturbing the line event.
#[test]
fn mixed_stationary_returns_keep_original_parameters_after_a_line_cut() {
    use hyperpath::{
        arrange_line_segments_with_cubic_beziers as pair,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let x = rq(9, 16);
        let cut = LinePathSegment::new(Point2::new(x.clone(), r(-1)), Point2::new(x, r(1)), policy)
            .unwrap();
        for reverse in [false, true] {
            let mut controls = [0, 1, -2, 3];
            let mut expected = [r(0), rq(1, 6), rq(1, 2), rq(2, 3), rq(3, 4), r(1)];
            if reverse {
                controls.reverse();
                expected.reverse();
                expected = expected.map(|t| r(1) - t);
            }
            let [a, b, c, d] = controls.map(|i| p(i, 0));
            let curves = [CubicBezier::new(a, b, c, d)];
            let lines = std::slice::from_ref(&cut);
            let original = pair(lines, &curves, policy).unwrap();
            let q = QuadraticBezier::new(p(-2, -1), p(-1, -1), p(0, 0));
            let result = mixed(lines, &[q], &curves, &[], policy).unwrap();
            assert_eq!(result.cubic_events, original.events);
            assert_eq!(original.exact_algebraic_breakpoint_promotions.len(), 1);
            assert_eq!(
                result
                    .cubic_algebraic_evidence
                    .exact_algebraic_breakpoint_promotions,
                original.exact_algebraic_breakpoint_promotions
            );
            assert_eq!(result.cubic_fragments.len(), 5);
            for (piece, window) in result.cubic_fragments.iter().zip(expected.windows(2)) {
                assert_eq!(piece.start.parameter, window[0]);
                assert_eq!(piece.end.parameter, window[1]);
                let t = (&window[0] + &window[1]) * rq(1, 2);
                let t = if reverse { r(1) - t } else { t };
                let u = r(2) * &t - r(1);
                assert_eq!(
                    piece.curve.eval(BezierParameter::new(1, 2).unwrap()),
                    Point2::new(r(3) * t * &u * u, r(0))
                );
            }
            assert_eq!(result.line_fragments.len(), 2);
            assert_eq!(result.cell_graph.edges.len(), 8);
            assert!(
                result
                    .cell_graph
                    .half_edges
                    .iter()
                    .all(|h| h.next.is_some())
            );
        }
    }
}

/// The abscissa returns to zero at t=1/2. A transverse ordinate
/// or a different ordinate at the turn rules out a stationary visit
/// to the endpoint. Two stationary endpoints are also insufficient.
#[test]
fn mixed_stationary_returns_require_both_coordinates_and_an_interior_turn() {
    use hyperpath::arrange_line_segments_with_mixed_beziers as mixed;
    for policy in POLICIES {
        for curve in [
            CubicBezier::new(p(0, 0), p(1, 1), p(-2, 0), p(3, -3)),
            CubicBezier::new(p(0, 0), p(1, 1), p(-2, 2), p(3, 3)),
            CubicBezier::new(p(0, 0), p(0, 0), p(3, 0), p(3, 0)),
        ] {
            let report = mixed(&[], &[], std::slice::from_ref(&curve), &[], policy).unwrap();
            assert_eq!(report.cubic_fragments.len(), 1);
            assert_eq!(report.cubic_fragments[0].curve, curve);
        }
    }
}

/// Two returns on perpendicular coordinate axes retain three incident
/// legs each. Cross-source records carry all nine endpoint pairings.
/// Sibling records preserve the source even after both expansions.
#[test]
fn mixed_stationary_returns_reindex_both_sources() {
    use hyperpath::{
        MixedCurveEndpointTangentClass::CounterClockwise, MixedCurveFragmentRef as F,
        MixedCurveFragmentSeparationClass as Class, MixedCurveSourceRef as S,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let curves = [
            CubicBezier::new(p(0, 0), p(1, 0), p(-2, 0), p(3, 0)),
            CubicBezier::new(p(0, 0), p(0, 9), p(0, -6), p(0, 3)),
        ];
        let report = mixed(&[], &[], &curves, &[], policy).unwrap();
        assert_eq!(report.cubic_fragments.len(), 7);
        assert_eq!(report.fragment_separations.len(), 21);
        let mut contacts = 0;
        for pair in &report.fragment_separations {
            let (F::Cubic(left), F::Cubic(right)) = (pair.left, pair.right) else {
                panic!("expected cubics")
            };
            assert_eq!(pair.left_source, S::Cubic(usize::from(left >= 4)));
            assert_eq!(pair.right_source, S::Cubic(usize::from(right >= 4)));
            if pair.left_source == pair.right_source {
                assert_eq!(pair.class, Class::SameSourceSibling);
            } else if pair.class == Class::EndpointContact {
                assert_eq!(pair.endpoint_tangent_class, Some(CounterClockwise));
                contacts += 1;
            } else {
                assert_eq!(pair.class, Class::RightBeforeLeftX);
            }
        }
        assert_eq!(contacts, 9);
        let origin = report
            .cell_graph
            .vertices
            .iter()
            .find(|v| v.point == p(0, 0))
            .unwrap();
        assert_eq!(origin.outgoing_half_edges.len(), 6);
        assert_eq!(report.cell_graph.edges.len(), 7);
        assert!(report.cell_graph.faces.is_empty());
    }
}

/// With x=3t(2t−1)² and y=3t, the two interior x extrema
/// are off both endpoint corners. Reusing the box comparisons rules
/// out the return without additional point equality or sign tests.
#[cfg(feature = "dispatch-trace")]
#[test]
fn mixed_stationary_returns_reuse_the_existing_box_tests() {
    use hyperpath::arrange_line_segments_with_mixed_beziers as mixed;
    use hyperreal::dispatch_trace;
    let curves = [CubicBezier::new(p(0, 0), p(1, 1), p(-2, 2), p(3, 3))];
    for policy in POLICIES {
        dispatch_trace::reset();
        let report =
            dispatch_trace::with_recording(|| mixed(&[], &[], &curves, &[], policy)).unwrap();
        assert_eq!(report.cubic_fragments.len(), 1);
        let trace = dispatch_trace::take_trace();
        let comparisons: Vec<_> = trace
            .dispatch
            .iter()
            .filter(|row| {
                row.layer == "hyperlimit"
                    && matches!(row.operation, "point2_equal" | "compare_reals")
            })
            .map(|row| (row.operation, row.path, row.count))
            .collect();
        assert_eq!(
            comparisons,
            [
                ("compare_reals", "exact-rational", 24),
                ("point2_equal", "exact-rational-x", 2)
            ]
        );
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }
}

/// The x component of the northward tangent is unresolved. Its positive
/// y separates it from zero and orders it between east and west.
/// Reverse the inputs and the traversal without changing the order.
#[test]
fn nonzero_departures_survive_an_unresolved_component() {
    for policy in POLICIES {
        for reverse in [false, true] {
            let mut controls = [
                [p(0, 0), p(-1, 0), p(-2, 0)],
                [p(0, 0), Point2::new(hidden_positive(), r(1)), p(0, 2)],
                [p(0, 0), p(1, 0), p(2, 0)],
            ];
            if reverse {
                controls.reverse();
                for row in &mut controls {
                    row.reverse();
                }
            }
            let events = [vec![], vec![], vec![]];
            let quadratic = controls
                .clone()
                .map(|[a, b, c]| QuadraticBezier::new(a, b, c));
            let conic = controls
                .clone()
                .map(|[a, b, c]| RationalQuadraticBezier::new(a, b, c, r(2), policy).unwrap());
            let stationary = controls.map(|[a, b, c]| {
                if reverse {
                    CubicBezier::new(a, b, c.clone(), c)
                } else {
                    CubicBezier::new(a.clone(), a, b, c)
                }
            });
            for graph in [
                arrange_quadratic_beziers(&quadratic, &events, policy)
                    .unwrap()
                    .cell_graph,
                arrange_rational_quadratic_beziers(&conic, &events, policy)
                    .unwrap()
                    .cell_graph,
                arrange_cubic_beziers(&stationary, &events, policy)
                    .unwrap()
                    .cell_graph,
            ] {
                assert_eq!(departures(&graph, &p(0, 0)), [p(2, 0), p(0, 2), p(-2, 0)]);
                assert_eq!(graph.edges.len(), 3);
                assert!(graph.faces.is_empty());
                assert!(graph.unresolved_walks.is_empty());
            }
        }
    }
}

/// The first square's interior witness (4,2) lies on the bottom of
/// its smaller child and on the extension of a disjoint square's base.
/// Only the inner square is a hole. All sides are native Bézier spans.
#[test]
fn horizontal_bezier_edges_preserve_loop_roles() {
    use hyperpath::CurveArrangementLoopRoleClass as Role;
    for policy in POLICIES {
        let mut q = Vec::new();
        let mut c = Vec::new();
        let mut w = Vec::new();
        for (x, y, s) in [(0, 0, 8), (2, 2, 4), (12, 2, 8)] {
            let corners = [(x, y), (x + s, y), (x + s, y + s), (x, y + s), (x, y)];
            for pair in corners.windows(2) {
                let [(a, b), (u, v)] = [pair[0], pair[1]];
                let m = p((a + u) / 2, (b + v) / 2);
                q.push(QuadraticBezier::new(p(a, b), m.clone(), p(u, v)));
                c.push(CubicBezier::new(p(a, b), p(a, b), p(u, v), p(u, v)));
                w.push(RationalQuadraticBezier::new(p(a, b), m, p(u, v), r(1), policy).unwrap());
            }
        }
        let events = vec![vec![]; 12];
        for graph in [
            arrange_quadratic_beziers(&q, &events, policy)
                .unwrap()
                .cell_graph,
            arrange_cubic_beziers(&c, &events, policy)
                .unwrap()
                .cell_graph,
            arrange_rational_quadratic_beziers(&w, &events, policy)
                .unwrap()
                .cell_graph,
        ] {
            assert_eq!(graph.faces.len(), 6);
            assert!(graph.unresolved_walks.is_empty());
            let mut bounded = graph
                .loop_roles
                .iter()
                .filter(|role| graph.faces[role.face].class == Face::Bounded);
            let outer = bounded.next().unwrap();
            let inner = bounded.next().unwrap();
            let remote = bounded.next().unwrap();
            assert!(bounded.next().is_none());
            assert_eq!(outer.representative.as_ref(), Some(&p(4, 2)));
            for role in [outer, remote] {
                assert_eq!(role.class, Role::Material, "{role:?}");
                assert_eq!(role.containment_depth, Some(0));
                assert!(role.containers.is_empty());
                assert_eq!(role.blocker, None);
            }
            assert_eq!(inner.class, Role::Hole);
            assert_eq!(inner.containers, [outer.face]);
            assert_eq!(inner.containment_depth, Some(1));
            assert_eq!(inner.blocker, None);
        }
    }
}

/// 16t(1−t) reaches 3 twice and misses 5. A tiny shift at zero or
/// at the peak can leave isolation undecided. An identically zero residual selects the
/// entire domain. Preserve these outcomes through the overlap index.
#[test]
fn inverse_boundaries_distinguish_empty_unresolved_and_continuous() {
    use hyperpath::{
        LineRationalQuadraticBezierArrangementError::UndecidablePointEquality,
        intersect_line_rational_quadratic_bezier,
    };
    use hypersolve::AlgebraicRootRepresentationStatus as Status;
    for policy in POLICIES {
        let conic = RationalQuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0), r(1), policy).unwrap();
        for (x, status, n, unresolved_origin) in [
            (r(3), Status::Represented, 2, false),
            (r(5), Status::NoRealRoots, 0, false),
            (
                hidden_positive(),
                Status::UnsupportedIsolationStatus,
                0,
                true,
            ),
            (
                r(4) + hidden_positive(),
                Status::UnsupportedIsolationStatus,
                0,
                false,
            ),
        ] {
            for reverse in [false, true] {
                let mut ends = [Point2::new(x.clone(), r(0)), p(6, 0)];
                if reverse {
                    ends.reverse();
                }
                let [a, b] = ends;
                let line = LinePathSegment::new(a, b, policy).unwrap();
                let direct = intersect_line_rational_quadratic_bezier(&line, &conic, policy);
                let overlap = direct.support_overlap.unwrap();
                let rows = &overlap.inverse_boundary_roots;
                let report = arrange_line_segments_with_rational_quadratic_beziers(
                    &[line],
                    std::slice::from_ref(&conic),
                    policy,
                );
                assert_eq!(rows.len(), 2);
                let i = usize::from(reverse);
                assert_eq!(rows[i].value, x);
                assert_eq!(rows[i].status, status);
                assert_eq!(rows[i].roots.len(), n);
                assert_eq!(rows[1 - i].status, Status::NoRealRoots);
                assert!(rows[1 - i].roots.is_empty());
                if unresolved_origin {
                    // The graph must distinguish the line endpoint from the
                    // conic origin before it can publish even incidence.
                    assert_eq!(report.unwrap_err(), UndecidablePointEquality);
                    continue;
                }
                let report = report.unwrap();
                assert_eq!(
                    &overlap,
                    report.events[0]
                        .intersection
                        .support_overlap
                        .as_ref()
                        .unwrap()
                );
                assert_eq!(overlap, report.support_overlaps[0].overlap);
                assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), n);
                if n == 2 {
                    for (root, t) in rows[i].roots.iter().zip([rq(1, 4), rq(3, 4)]) {
                        assert_eq!(root.parameter.exact_point_witness(), Some(&t));
                    }
                }
            }
        }
        let constant =
            RationalQuadraticBezier::new(p(0, 0), p(0, 0), p(0, 0), r(1), policy).unwrap();
        let line = LinePathSegment::new(p(0, 0), p(6, 0), policy).unwrap();
        let rows = intersect_line_rational_quadratic_bezier(&line, &constant, policy)
            .support_overlap
            .unwrap()
            .inverse_boundary_roots;
        assert_eq!(rows[0].status, Status::IdenticallyZero);
        assert_eq!(rows[1].status, Status::NoRealRoots);
        assert!(rows.iter().all(|r| r.roots.is_empty()));
    }
}

/// For x=8t³ the axial boundary x=1 selects t=1/2. For y=8t³ the
/// horizontal line selects the same parameter as an isolated contact.
#[test]
fn cubic_support_and_inverse_rows_retain_their_status() {
    use hyperpath::arrange_line_segments_with_cubic_beziers;
    use hypersolve::AlgebraicRootRepresentationStatus as Status;
    for policy in POLICIES {
        let axial = CubicBezier::new(p(0, 0), p(0, 0), p(0, 0), p(8, 0));
        let line = LinePathSegment::new(p(1, 0), p(2, 0), policy).unwrap();
        let report = arrange_line_segments_with_cubic_beziers(&[line], &[axial], policy).unwrap();
        let event = &report.events[0].intersection;
        assert_eq!(event.algebraic_support_status, None);
        let overlap = event.support_overlap.as_ref().unwrap();
        assert_eq!(overlap, &report.support_overlaps[0].overlap);
        assert_eq!(overlap.inverse_boundary_roots.len(), 2);
        for row in &overlap.inverse_boundary_roots {
            assert_eq!(row.status, Status::Represented);
            assert_eq!(row.roots.len(), 1);
        }
        assert_eq!(
            report.exact_algebraic_overlap_breakpoint_promotions.len(),
            1
        );
        assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 2));
        let cubic = CubicBezier::new(p(0, 0), p(1, 0), p(2, 0), p(3, 8));
        let line = LinePathSegment::new(p(0, 1), p(3, 1), policy).unwrap();
        let report = arrange_line_segments_with_cubic_beziers(&[line], &[cubic], policy).unwrap();
        let event = &report.events[0].intersection;
        assert_eq!(event.algebraic_support_status, Some(Status::Represented));
        assert_eq!(event.algebraic_support_roots.len(), 1);
        assert_eq!(report.exact_algebraic_breakpoint_promotions.len(), 1);
        assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 2));
        assert_eq!(report.cubic_fragments.len(), 2);
        assert_eq!(report.line_fragments.len(), 2);
    }
}

/// A gap on the y axis separates the boxes even if one x comparison
/// cannot be decided. Without either proof, keep the refusal.
#[test]
fn mixed_independent_axis_gap() {
    use hyperpath::{
        LineMixedBezierArrangementError::UndecidablePointEquality,
        MixedCurveEndpointRelation::Distinct,
        MixedCurveFragmentSeparationClass::{LeftBelowRightY, RightBelowLeftY},
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let left = QuadraticBezier::new(p(-2, 0), p(-1, 0), p(0, 0));
        let right =
            |y| QuadraticBezier::new(Point2::new(hidden_positive(), r(y)), p(1, y), p(3, y));
        for (pair, gap) in [
            ([left.clone(), right(2)], LeftBelowRightY),
            ([right(2), left.clone()], RightBelowLeftY),
        ] {
            let report = mixed(&[], &pair, &[], &[], policy).unwrap();
            assert_eq!(report.fragment_separations.len(), 1);
            let proof = &report.fragment_separations[0];
            assert_eq!(proof.class, gap);
            assert_eq!(proof.endpoint_relations(), Some([[Distinct; 2]; 2]));
            assert_eq!(report.cell_graph.edges.len(), 2);
            assert_eq!(report.cell_graph.vertices.len(), 4);
        }
        assert_eq!(
            mixed(&[], &[left.clone(), right(0)], &[], &[], policy).unwrap_err(),
            hyperpath::LineMixedBezierArrangementError::Quadratic(
                hyperpath::LineQuadraticBezierArrangementError::UndecidablePointEquality
            )
        );
        let right = RationalQuadraticBezier::new(
            Point2::new(hidden_positive(), r(0)),
            p(1, 0),
            p(3, 0),
            r(1),
            policy,
        )
        .unwrap();
        assert_eq!(
            mixed(&[], &[left], &[], &[right], policy).unwrap_err(),
            UndecidablePointEquality
        );
    }
}

/// On L(t) = (ht,t) the visits differ by more than h in y but only
/// h(h + 2⁻²⁰⁴⁸) in x. The source order certifies that tiny displacement.
/// Direct construction without an incidence proof still has to refuse.
#[test]
fn incident_cuts_inherit_the_line_orders() {
    use hyperpath::{
        LinePathSegmentError, arrange_line_segments_with_cubic_beziers,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    use std::cmp::Ordering::Less;
    for policy in POLICIES {
        let h = r(2).powi_i64(-350).unwrap();
        let half = rq(1, 2);
        let [a, b] =
            [half.clone(), &half + &h + hidden_positive()].map(|y| Point2::new(&h * &y, y));
        assert_eq!(
            hyperlimit::point2_equal(&a, &b, policy).value(),
            Some(false)
        );
        assert_eq!(
            LinePathSegment::new(a.clone(), b.clone(), policy).unwrap_err(),
            LinePathSegmentError::PredicateUnresolved
        );
        let lines = [LinePathSegment::new(p(0, 0), Point2::new(h, r(1)), policy).unwrap()];
        let check = |middle: &LinePathSegment, graph: &CurveArrangementCellGraph| {
            assert_eq!(middle.start(), &a);
            assert_eq!(
                hyperlimit::point2_equal(middle.end(), &b, policy).value(),
                Some(true)
            );
            assert_eq!(middle.bounds_min(), &a);
            assert_eq!(middle.bounds_max(), middle.end());
            assert_eq!(middle.facts().endpoint_order, [Less, Less]);
            assert_eq!(middle.facts().axis_aligned, None);
            assert_eq!(graph.vertices.len(), 4);
            assert_eq!(graph.edges.len(), 4);
            assert_eq!(graph.faces.len(), 2);
            assert!(graph.unresolved_walks.is_empty());
            assert!(graph.half_edges.iter().all(|h| h.next.is_some()));
        };

        let m = Point2::new(r(1), half);
        let q = [QuadraticBezier::new(a.clone(), m.clone(), b.clone())];
        let c = [CubicBezier::new(
            a.clone(),
            m.clone(),
            Point2::new(r(1) + &b.x - &a.x, b.y.clone()),
            b.clone(),
        )];
        let w = [
            RationalQuadraticBezier::new(a.clone(), m.clone(), b.clone(), r(1), policy).unwrap(),
        ];
        let quadratic = arrange_line_segments_with_quadratic_beziers(&lines, &q, policy).unwrap();
        assert_eq!(quadratic.line_fragments.len(), 3);
        check(&quadratic.line_fragments[1].segment, &quadratic.cell_graph);
        let cubic = arrange_line_segments_with_cubic_beziers(&lines, &c, policy).unwrap();
        assert_eq!(cubic.line_fragments.len(), 3);
        check(&cubic.line_fragments[1].segment, &cubic.cell_graph);
        let conic =
            arrange_line_segments_with_rational_quadratic_beziers(&lines, &w, policy).unwrap();
        assert_eq!(conic.line_fragments.len(), 3);
        check(&conic.line_fragments[1].segment, &conic.cell_graph);

        // Either traversal of the arch can use the same chord. Its
        // interior leaves the chord box, so the extrema still matter.
        for curve in [
            q[0].clone(),
            QuadraticBezier::new(b.clone(), m.clone(), a.clone()),
        ] {
            let report = mixed(&lines, &[curve], &[], &[], policy).unwrap();
            assert_eq!(report.line_fragments.len(), 3);
            check(&report.line_fragments[1].segment, &report.cell_graph);
            let bounds = &report.fragment_envelopes[0];
            assert_eq!(bounds.x_min, a.x);
            assert_eq!(bounds.y_min, a.y);
            assert_eq!(bounds.y_max, b.y);
            assert_eq!(real_order(&b.x, &bounds.x_max), Less);
        }
    }
}

/// Two arches contribute one cut each to a nearly vertical line.
/// The conic y(t) = 1 − (1 − b_y)(1 − t)² is strictly increasing
/// inside the span. A root near the unit limit in power coordinates
/// must not hide the proof from its homogeneous controls.
#[test]
fn merged_line_between_separate_arches() {
    use hyperpath::{
        MixedCurveFragmentSeparationClass::LeftBelowRightY,
        arrange_line_segments_with_mixed_beziers as mixed,
    };
    for policy in POLICIES {
        let h = r(2).powi_i64(-350).unwrap();
        let half = rq(1, 2);
        let [a, b] = [half.clone(), half + &h + hidden_positive()].map(|y| Point2::new(&h * &y, y));
        let end = Point2::new(h, r(1));
        let lines = [LinePathSegment::new(p(0, 0), end.clone(), policy).unwrap()];
        let q = [QuadraticBezier::new(p(0, 0), p(1, 0), a.clone())];
        let w = [RationalQuadraticBezier::new(b.clone(), p(1, 1), end, r(1), policy).unwrap()];
        let report = mixed(&lines, &q, &[], &w, policy).unwrap();
        assert_eq!(report.line_fragments.len(), 3);
        let bridge = &report.line_fragments[1].segment;
        assert_eq!(bridge.bounds_min(), &a);
        assert_eq!(bridge.bounds_max(), &b);
        assert_eq!(
            bridge.facts().endpoint_order,
            lines[0].facts().endpoint_order
        );
        assert_eq!(report.fragment_envelopes[0].y_max, a.y);
        assert_eq!(report.fragment_envelopes[1].y_min, b.y);
        assert_eq!(report.fragment_envelopes[1].y_max, r(1));
        assert_eq!(report.fragment_separations[0].class, LeftBelowRightY);
        let graph = &report.cell_graph;
        assert_eq!(graph.vertices.len(), 4);
        assert_eq!(graph.edges.len(), 5);
        assert_eq!(graph.faces.len(), 3);
        assert_eq!(
            graph
                .faces
                .iter()
                .filter(|f| f.class == Face::Bounded)
                .count(),
            2
        );
        assert!(graph.unresolved_walks.is_empty());
    }
}

/// Two horizontal degree elevations cross x = h y in increasing
/// height order. The hidden term can enter through either the second
/// ordinate or the slope. The graph is a tree with two four-way cuts.
#[test]
fn symbolic_quadratic_cuts_preserve_departures() {
    for policy in POLICIES {
        for n in [310, 350, 400] {
            let h = r(2).powi_i64(-n).unwrap();
            let half = rq(1, 2);
            for (slope, upper) in [
                (h.clone(), &half + &h + hidden_positive()),
                (&h + hidden_positive(), &half + &h),
            ] {
                let heights = [half.clone(), upper];
                let line = LinePathSegment::new(p(0, 0), Point2::new(slope, r(1)), policy).unwrap();
                let lines = [line];
                let at = |x, y: &Real| Point2::new(r(x), y.clone());
                let curves = heights
                    .each_ref()
                    .map(|y| QuadraticBezier::new(at(-1, y), at(0, y), at(1, y)));
                let conics = heights.each_ref().map(|y| {
                    RationalQuadraticBezier::new(at(-1, y), at(0, y), at(1, y), r(1), policy)
                        .unwrap()
                });
                let check = |middle: &LinePathSegment, graph: &CurveArrangementCellGraph| {
                    assert_eq!(graph.vertices.len(), 8);
                    assert_eq!(graph.edges.len(), 7);
                    assert_eq!(graph.half_edges.len(), 14);
                    assert!(graph.faces.is_empty());
                    let [a, b] = [middle.start(), middle.end()];
                    assert_eq!([&a.y, &b.y], heights.each_ref());
                    for (cut, up, down) in [(a, b, lines[0].start()), (b, lines[0].end(), a)] {
                        assert_eq!(
                            departures(graph, cut),
                            [at(1, &cut.y), up.clone(), at(-1, &cut.y), down.clone()]
                        );
                    }
                };
                let q =
                    arrange_line_segments_with_quadratic_beziers(&lines, &curves, policy).unwrap();
                assert_eq!(q.line_fragments.len(), 3);
                check(&q.line_fragments[1].segment, &q.cell_graph);
                assert_eq!(q.bezier_fragments.len(), 4);
                for fragment in &q.bezier_fragments {
                    let curve = &fragment.curve;
                    for point in [curve.start(), curve.control(), curve.end()] {
                        assert_eq!(point.y, heights[fragment.source_curve]);
                    }
                }
                let w =
                    arrange_line_segments_with_rational_quadratic_beziers(&lines, &conics, policy)
                        .unwrap();
                assert_eq!(w.line_fragments.len(), 3);
                check(&w.line_fragments[1].segment, &w.cell_graph);
                assert_eq!(w.conic_fragments.len(), 4);
                for fragment in &w.conic_fragments {
                    for point in [
                        &fragment.start_control,
                        &fragment.control,
                        &fragment.end_control,
                    ] {
                        assert_eq!(point.w, r(1));
                        assert_eq!(point.y, heights[fragment.source_curve]);
                    }
                }
                let mixed = hyperpath::arrange_line_segments_with_mixed_beziers(
                    &lines,
                    &curves[..1],
                    &[],
                    &conics[1..],
                    policy,
                )
                .unwrap();
                assert_eq!(mixed.line_fragments.len(), 3);
                check(&mixed.line_fragments[1].segment, &mixed.cell_graph);
                assert_eq!(mixed.fragment_envelopes.len(), 4);
                for bounds in &mixed.fragment_envelopes {
                    assert_eq!(bounds.y_min, bounds.y_max);
                }
            }
        }
    }
}

/// With endpoints (−1,0),(1,0) and middle control (0,1), equal
/// endpoint heights still give y = (1−x²)/2 at unit weight.
/// At weight two, x = 1/2 gives 2t²+2t−3 = 0 and y = (4−√7)/3.
#[test]
fn symbolic_quadratic_cuts_keep_bowed_and_weighted_images() {
    use hyperpath::intersect_line_rational_quadratic_bezier;
    use std::cmp::Ordering::Equal;
    for policy in POLICIES {
        let vertical = |x: Real| {
            LinePathSegment::new(Point2::new(x.clone(), r(-1)), Point2::new(x, r(1)), policy)
                .unwrap()
        };
        let conic = |weight| {
            RationalQuadraticBezier::new(p(-1, 0), p(0, 1), p(1, 0), r(weight), policy).unwrap()
        };
        let line = vertical(rq(1, 2) * r(2).sqrt().unwrap());
        let q = intersect_line_quadratic_bezier(
            &line,
            &QuadraticBezier::new(p(-1, 0), p(0, 1), p(1, 0)),
            policy,
        );
        let w = intersect_line_rational_quadratic_bezier(&line, &conic(1), policy);
        assert_eq!(q.intersections.len(), 1);
        assert_eq!(w.intersections.len(), 1);
        for hit in [&q.intersections[0].point, &w.intersections[0].point] {
            assert_eq!(real_order(&hit.y, &rq(1, 4)), Equal);
        }
        let weighted =
            intersect_line_rational_quadratic_bezier(&vertical(rq(1, 2)), &conic(2), policy);
        assert_eq!(weighted.intersections.len(), 1);
        let hit = &weighted.intersections[0];
        assert_eq!(
            real_order(&hit.parameter, &(rq(1, 2) * (r(7).sqrt().unwrap() - r(1)))),
            Equal
        );
        assert_eq!(
            real_order(&hit.point.y, &(rq(1, 3) * (r(4) - r(7).sqrt().unwrap()))),
            Equal
        );
    }
}

/// Reflect the horizontal fixture across y = x. A tiny vertical
/// displacement now decides which half of the circle contains each
/// line ray. Reversing the line must preserve the geometric order.
#[test]
fn symbolic_quadratic_cuts_use_both_line_directions() {
    use hyperpath::arrange_line_segments_with_mixed_beziers;
    for policy in POLICIES {
        let h = r(2).powi_i64(-350).unwrap();
        let left = rq(1, 2);
        let right = &left + &h + hidden_positive();
        let at = |x: &Real, y| Point2::new(x.clone(), r(y));
        let q = QuadraticBezier::new(at(&left, 1), at(&left, 0), at(&left, -1));
        let w = RationalQuadraticBezier::new(
            at(&right, 1),
            at(&right, 0),
            at(&right, -1),
            r(1),
            policy,
        )
        .unwrap();
        let start = p(0, 0);
        let end = Point2::new(r(1), h);
        for reverse in [false, true] {
            let (from, to) = if reverse {
                (&end, &start)
            } else {
                (&start, &end)
            };
            let lines = [LinePathSegment::new(from.clone(), to.clone(), policy).unwrap()];
            let report = arrange_line_segments_with_mixed_beziers(
                &lines,
                std::slice::from_ref(&q),
                &[],
                std::slice::from_ref(&w),
                policy,
            )
            .unwrap();
            assert_eq!(report.line_fragments.len(), 3);
            let middle = &report.line_fragments[1].segment;
            let (a, b) = if reverse {
                (middle.end(), middle.start())
            } else {
                (middle.start(), middle.end())
            };
            assert_eq!(a.x, left);
            assert_eq!(b.x, right);
            let graph = &report.cell_graph;
            for (cut, east, west) in [(a, b, &start), (b, &end, a)] {
                assert_eq!(
                    departures(graph, cut),
                    [east.clone(), at(&cut.x, 1), west.clone(), at(&cut.x, -1)]
                );
            }
        }
    }
}
