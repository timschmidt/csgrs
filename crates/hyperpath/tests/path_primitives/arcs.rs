//! Check how line and circle contacts cut directed arcs. A full turn
//! returns to its seam, even when no other breakpoint survives. Use
//! signed face integrals and nesting to distinguish the resulting walks.

use super::{p, pq, r, rq};
use hyperlimit::PredicatePolicy;
use hyperpath::{
    ArcDirection, CurveArrangementCellFaceClass, CurveArrangementLoopRoleClass,
    ExplicitArcArrangementClass, ExplicitCircularArc, LineArcArrangementEventClass,
    LinePathSegment, arrange_explicit_arcs, arrange_line_segments_with_explicit_arcs,
};
use hyperreal::Real;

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
    assert_eq!(report.arc_fragments[2].arc.start(), &p(-5, 0));
    assert_eq!(report.arc_fragments[2].arc.end(), &p(5, 0));
    assert_eq!(report.arc_fragments[2].arc.direction(), ArcDirection::Ccw);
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

/// The line in direction (3, 4) meets the circle at opposite ends
/// of a diameter. The line reaches (−3, −4) first. The circular
/// traversal from the east seam reaches (3, 4) first.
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
    assert_eq!(
        report.arc_breakpoints[0]
            .iter()
            .map(|cut| cut.point.clone())
            .collect::<Vec<_>>(),
        [p(5, 0), p(3, 4), p(-3, -4)]
    );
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

/// The horizontal ray from (0, 1/2) grazes the smaller circle
/// at (4, 1/2). Neither disk contains the other’s witness.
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
        report
            .cell_graph
            .loop_roles
            .iter()
            .any(|role| role.class == CurveArrangementLoopRoleClass::Material
                && role.representative == Some(pq(0, 1, 1, 2)))
    );
    assert!(
        !report
            .cell_graph
            .loop_roles
            .iter()
            .any(|role| role.class == CurveArrangementLoopRoleClass::Uncertain)
    );
}
