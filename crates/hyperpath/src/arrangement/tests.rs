//! Source attribution and uncertainty at the arrangement's private breakpoint boundaries.

use super::*;
include!("../../../hypersolve/tests/support/hidden_positive.rs");

/// Use an unresolved radial perturbation to distinguish missing incidence from a proved miss.
#[test]
fn breakpoint_incidence_errors_identify_the_source() {
    let origin = Point2::new(0.into(), 0.into());
    let pole = Point2::new(1.into(), 0.into());
    let segment =
        LinePathSegment::new(origin.clone(), pole.clone(), PredicatePolicy::STRICT).unwrap();
    let circle = ExplicitCircularArc::new(
        origin,
        1.into(),
        pole.clone(),
        pole,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let h = hidden_positive();
    let line_error = make_breakpoint(
        7,
        &segment,
        Point2::new(0.into(), h.clone()),
        PredicatePolicy::STRICT,
    )
    .unwrap_err();
    assert_eq!(
        line_error,
        LineArrangementError::UndecidableSegmentIncidence { segment: 7 }
    );
    let arc_error = make_arc_breakpoint(
        11,
        &circle,
        Point2::new(Real::one() + h, 0.into()),
        PredicatePolicy::STRICT,
    )
    .unwrap_err();
    assert_eq!(
        arc_error,
        ExplicitArcArrangementError::UndecidableArcIncidence { arc: 11 }
    );
}

/// The point at angle h is mathematically in the first half-turn. Unresolved angular order belongs to arc nine.
#[test]
fn full_turn_ranking_reports_the_input_arc() {
    let origin = Point2::new(0.into(), 0.into());
    let seam = Point2::new(1.into(), 0.into());
    let circle = ExplicitCircularArc::new(
        origin,
        1.into(),
        seam.clone(),
        seam,
        ArcDirection::Ccw,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let h = hidden_positive();
    let near = ExplicitArcArrangementBreakpoint {
        arc: 9,
        point: Point2::new(h.clone().cos(), h.sin()),
    };
    let north = ExplicitArcArrangementBreakpoint {
        arc: 9,
        point: Point2::new(0.into(), 1.into()),
    };
    assert_eq!(
        compare_full_circle_breakpoints(&near, &north, &circle, PredicatePolicy::STRICT),
        Err(ExplicitArcArrangementError::UndecidableArcOrder { arc: 9 })
    );
}

/// A closed triangle of unresolved signed area has a face-area blocker attached to its first edge.
#[test]
fn unresolved_face_area_reports_the_edge() {
    let vertices = [
        Point2::new(0.into(), 0.into()),
        Point2::new(1.into(), 0.into()),
        Point2::new(1.into(), hidden_positive()),
    ]
    .map(|point| LineArrangementCellVertex {
        point,
        outgoing_half_edges: Vec::new(),
    });
    let mut half_edges = Vec::new();
    for i in 0..3 {
        let j = (i + 1) % 3;
        half_edges.push(LineArrangementHalfEdge {
            edge: i,
            from: i,
            to: j,
            twin: 2 * i + 1,
            next: Some(2 * j),
        });
        half_edges.push(LineArrangementHalfEdge {
            edge: i,
            from: j,
            to: i,
            twin: 2 * i,
            next: Some(2 * ((i + 2) % 3) + 1),
        });
    }
    assert_eq!(
        line_cell_faces(&vertices, &half_edges, PredicatePolicy::STRICT),
        Err(LineArrangementError::UndecidableCellArea { edge: 0 })
    );
}
