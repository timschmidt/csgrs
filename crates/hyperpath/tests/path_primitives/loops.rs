//! Follow supplied parameter cuts into native polynomial and homogeneous
//! fragments. Check signed area, containment parity and the provenance
//! of coincident traversals on the resulting cell graph.

use super::{p, pq, r, rq};
use hyperlimit::{Point2, PredicatePolicy, compare_reals};
use hyperpath::{
    ArcDirection, BezierParameter, CubicBezier, CurveArrangementCellEdgeKind,
    CurveArrangementCellFaceClass, CurveArrangementLoopRoleBlocker, CurveArrangementLoopRoleClass,
    ExplicitCircularArc, QuadraticBezier, RationalQuadraticBezier, arrange_cubic_beziers,
    arrange_explicit_arcs, arrange_quadratic_beziers, arrange_rational_quadratic_beziers,
};
use hyperreal::{Rational, Real};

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

/// Each cap has doubled area of magnitude 128/3. Check the signed
/// total on each walk and the depth of the bounded face.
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

/// The right branch has height 3/8 + (2t − 1)³. The left witness
/// ray crosses at x = 4 with multiplicity three and at x = 25/4 on
/// the return. Both loops must have depth zero.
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
    let mut material = report.cell_graph.loop_roles.iter().filter(|role| {
        role.class == CurveArrangementLoopRoleClass::Material && role.containment_depth == Some(0)
    });
    assert_eq!(material.clone().count(), 2);
    assert!(
        material
            .clone()
            .all(|role| role.containers.is_empty() && role.blocker.is_none())
    );
    assert!(
        material.any(|role| role
            .representative
            .as_ref()
            .is_some_and(
                |point| compare_reals(&point.x, &r(3), PredicatePolicy::STRICT).value()
                    == Some(std::cmp::Ordering::Greater)
            ))
    );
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
