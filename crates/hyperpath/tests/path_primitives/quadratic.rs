//! Compare axial and oblique line contacts with quadratic restrictions.
//! Trace double roots, irrational cuts and multiple inverse visits
//! through the finite line and curve domains.

use super::{p, pq, r, rq};
use hyperlimit::{PredicatePolicy, compare_reals};
use hyperpath::{
    CurveArrangementCellFaceClass, LinePathSegment, LineQuadraticBezierIntersectionClass,
    QuadraticBezier, arrange_line_segments_with_quadratic_beziers,
    intersect_axis_aligned_line_quadratic_bezier, intersect_line_quadratic_bezier,
};

/// The closing chord meets the arch at both ends of the unit interval.
#[test]
fn line_quadratic_bezier_intersection_finds_endpoint_events() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(0, 0), p(8, 0));

    let report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(
        report.class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, r(0));
    assert_eq!(report.intersections[0].point, p(0, 0));
    assert_eq!(report.intersections[1].parameter, r(1));
    assert_eq!(report.intersections[1].point, p(8, 0));
}

/// A horizontal at the arch maximum has one regular double root at t=1/2.
#[test]
fn line_quadratic_bezier_intersection_classifies_tangent_event() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(0, 2), p(8, 2));

    let report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::Tangent);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 2));
    assert_eq!(report.intersections[0].point, p(4, 2));
}

/// Shortening the chord to the left endpoint excludes the other support root.
#[test]
fn line_quadratic_bezier_intersection_clips_to_segment_bounds() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(-1, 0), p(1, 0));

    let report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::OnePoint);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, r(0));
    assert_eq!(report.intersections[0].point, p(0, 0));
}

/// The middle half of an affine quadratic lifts to parameters 1/4 and 3/4.
#[test]
fn line_quadratic_bezier_intersection_promotes_degree_elevated_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, p(2, 0));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, p(6, 0));
}

/// Only the general predicate can clip the diagonal through the quarter and half
/// visits.
#[test]
fn line_quadratic_bezier_intersection_solves_general_diagonal_secant() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));
    let line = strict_segment!(p(0, 1), p(8, 5));

    let axis_report =
        intersect_axis_aligned_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);
    assert_eq!(
        axis_report.class,
        LineQuadraticBezierIntersectionClass::Unknown
    );

    let report = intersect_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(
        report.class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(1, 1, 3, 2));
    assert_eq!(report.intersections[1].parameter, rq(1, 2));
    assert_eq!(report.intersections[1].point, p(2, 2));
}

/// The line y=x+1/2 touches the arch once at (1,3/2).
#[test]
fn line_quadratic_bezier_intersection_solves_general_diagonal_tangent() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));
    let line = strict_segment!(pq(0, 1, 1, 2), pq(3, 1, 7, 2));

    let report = intersect_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::Tangent);
    assert_eq!(report.intersections.len(), 1);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(1, 1, 3, 2));
}

/// Invert both endpoints on the diagonal image x=y=2t+t².
#[test]
fn line_quadratic_bezier_intersection_promotes_general_nonlinear_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(1, 1), p(3, 3));
    let line = strict_segment!(pq(9, 16, 9, 16), pq(33, 16, 33, 16));

    let report = intersect_line_quadratic_bezier(&line, &curve, PredicatePolicy::STRICT);

    assert_eq!(report.class, LineQuadraticBezierIntersectionClass::Overlap);
    assert_eq!(report.intersections.len(), 2);
    assert_eq!(report.intersections[0].parameter, rq(1, 4));
    assert_eq!(report.intersections[0].point, pq(9, 16, 9, 16));
    assert_eq!(report.intersections[1].parameter, rq(3, 4));
    assert_eq!(report.intersections[1].point, pq(33, 16, 33, 16));
}

/// The horizontal at height three meets both quarter visits. Check source intervals and graph counts.
#[test]
fn line_quadratic_bezier_arrangement_splits_certified_secant_roots() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let line = strict_segment!(p(0, 3), p(8, 3));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.bezier_fragments.len(), 3);
    assert_eq!(report.line_breakpoints[0][0].point, p(0, 3));
    assert_eq!(report.line_breakpoints[0][1].point, p(2, 3));
    assert_eq!(report.line_breakpoints[0][2].point, p(6, 3));
    assert_eq!(report.line_breakpoints[0][3].point, p(8, 3));
    assert_eq!(report.bezier_breakpoints[0][0].parameter, r(0));
    assert_eq!(report.bezier_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.bezier_breakpoints[0][2].parameter, rq(3, 4));
    assert_eq!(report.bezier_breakpoints[0][3].parameter, r(1));
    assert_eq!(report.bezier_fragments[0].curve.end(), &p(2, 3));
    assert_eq!(report.bezier_fragments[1].curve.start(), &p(2, 3));
    assert_eq!(report.bezier_fragments[1].curve.end(), &p(6, 3));
    assert_eq!(report.bezier_fragments[2].curve.start(), &p(6, 3));
    assert_eq!(report.cell_graph.vertices.len(), 6);
    assert_eq!(report.cell_graph.edges.len(), 6);
    assert_eq!(report.cell_graph.half_edges.len(), 12);
}

/// Check the diagonal meets at one quarter and one half and splits each operand into three.
#[test]
fn line_quadratic_bezier_arrangement_splits_general_diagonal_secant_roots() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 4), p(4, 0));
    let line = strict_segment!(p(0, 1), p(8, 5));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.bezier_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.bezier_breakpoints[0][1].point, pq(1, 1, 3, 2));
    assert_eq!(report.bezier_breakpoints[0][2].parameter, rq(1, 2));
    assert_eq!(report.bezier_breakpoints[0][2].point, p(2, 2));
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.bezier_fragments.len(), 3);
    assert_eq!(
        report.cell_graph.half_edges.len(),
        report.cell_graph.edges.len() * 2
    );
}

/// The parabolic cap has height 16t(1−t) over x = 8t. Its doubled area is 128/3.
#[test]
fn line_quadratic_bezier_cell_graph_schedules_parabolic_face() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let chord = strict_segment!(p(0, 0), p(8, 0));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[chord], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 1);
    assert_eq!(report.cell_graph.vertices.len(), 2);
    assert_eq!(report.cell_graph.edges.len(), 2);
    assert_eq!(report.cell_graph.half_edges.len(), 4);
    assert_eq!(report.cell_graph.faces.len(), 2);
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Bounded && face.signed_area_twice == rq(128, 3)
    }));
    assert!(report.cell_graph.faces.iter().any(|face| {
        face.class == CurveArrangementCellFaceClass::Exterior
            && face.signed_area_twice == -rq(128, 3)
    }));
}

/// The roots (2 ± √2)/4 of 8t(1−t) = 1 split both the arch and the
/// horizontal secant. At each root both charts must give (8t, 1).
#[test]
fn line_quadratic_bezier_arrangement_splits_exact_algebraic_secant_roots() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(0, 1), p(8, 1));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::TwoPoints
    );
    assert_eq!(report.events[0].intersection.intersections.len(), 2);
    assert_eq!(report.line_breakpoints[0].len(), 4);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 3);
    assert_eq!(report.bezier_fragments.len(), 3);
    let delta = r(2).sqrt().unwrap() * rq(1, 4);
    for (i, t) in [(1, rq(1, 2) - delta.clone()), (2, rq(1, 2) + delta)] {
        let cut = &report.bezier_breakpoints[0][i];
        assert_eq!(
            compare_reals(&cut.parameter, &t, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Equal)
        );
        let x = r(8) * t;
        for point in [
            &cut.point,
            &report.line_breakpoints[0][i].point,
            report.line_fragments[i - 1].segment.end(),
            report.line_fragments[i].segment.start(),
            report.bezier_fragments[i - 1].curve.end(),
            report.bezier_fragments[i].curve.start(),
        ] {
            assert_eq!(
                compare_reals(&point.x, &x, PredicatePolicy::STRICT).value(),
                Some(std::cmp::Ordering::Equal)
            );
            assert_eq!(
                compare_reals(&point.y, &r(1), PredicatePolicy::STRICT).value(),
                Some(std::cmp::Ordering::Equal)
            );
        }
    }
}

/// The double root at the apex gives one interior cut per source and a common endpoint
/// at (4, 2).
#[test]
fn line_quadratic_bezier_arrangement_splits_tangent_curve_once() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(8, 0));
    let line = strict_segment!(p(0, 2), p(8, 2));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Tangent
    );
    assert_eq!(report.line_breakpoints[0].len(), 3);
    assert_eq!(report.bezier_breakpoints[0].len(), 3);
    assert_eq!(report.bezier_breakpoints[0][1].parameter, rq(1, 2));
    assert_eq!(report.bezier_fragments.len(), 2);
    assert_eq!(report.bezier_fragments[0].curve.end(), &p(4, 2));
    assert_eq!(report.bezier_fragments[1].curve.start(), &p(4, 2));
}

/// Clipping the degree-elevated line x = 8t to [2, 6] cuts only the quadratic, at the
/// quarter and three-quarter parameters.
#[test]
fn line_quadratic_bezier_arrangement_splits_degree_elevated_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 3);
    assert_eq!(report.bezier_breakpoints[0][1].parameter, rq(1, 4));
    assert_eq!(report.bezier_breakpoints[0][2].parameter, rq(3, 4));
}

/// Invert x = 2t + t² at 9/16 and 33/16. The two exact boundaries split only the
/// quadratic.
#[test]
fn line_quadratic_bezier_arrangement_promotes_monotone_nonlinear_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(1, 0), p(3, 0));
    let line = strict_segment!(pq(9, 16, 0, 1), pq(33, 16, 0, 1));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.events[0].intersection.intersections.len(), 2);
    assert_eq!(
        report.events[0].intersection.intersections[0].parameter,
        rq(1, 4)
    );
    assert_eq!(
        report.events[0].intersection.intersections[1].parameter,
        rq(3, 4)
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 3);
}

/// The same nonlinear chart on the diagonal gives two rational cuts. The graph keeps one
/// line and three quadratic edges.
#[test]
fn line_quadratic_bezier_arrangement_promotes_general_nonlinear_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(1, 1), p(3, 3));
    let line = strict_segment!(pq(9, 16, 9, 16), pq(33, 16, 33, 16));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.events[0].intersection.intersections.len(), 2);
    assert_eq!(
        report.events[0].intersection.intersections[0].parameter,
        rq(1, 4)
    );
    assert_eq!(
        report.events[0].intersection.intersections[1].parameter,
        rq(3, 4)
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 3);
    assert_eq!(report.cell_graph.edges.len(), 4);
    assert_eq!(report.cell_graph.half_edges.len(), 8);
}

/// The two positive inverse roots of x = 4t + 4t² at 2 and 6 are irrational.
/// Both must split the quadratic, giving three spans.
#[test]
fn line_quadratic_bezier_arrangement_promotes_ordered_algebraic_overlap() {
    let curve = QuadraticBezier::new(p(0, 0), p(2, 0), p(8, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Overlap
    );
    assert_eq!(report.events[0].intersection.intersections.len(), 2);
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 4);
    assert_eq!(report.line_fragments.len(), 1);
    assert_eq!(report.bezier_fragments.len(), 3);
    for (i, x) in [(1, 2), (2, 6)] {
        let cut = &report.bezier_breakpoints[0][i];
        let t = (r(x + 1).sqrt().unwrap() - r(1)) * rq(1, 2);
        assert_eq!(
            compare_reals(&cut.parameter, &t, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Equal)
        );
        assert_eq!(cut.point, p(x, 0));
    }
}

/// A collinear return through x = 2 makes the overlap unresolved. Neither source
/// receives an interior cut.
#[test]
fn line_quadratic_bezier_arrangement_keeps_nonmonotone_line_image_overlap_unknown() {
    let curve = QuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0));
    let line = strict_segment!(p(2, 0), p(6, 0));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Unknown
    );
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 2);
}

/// On the diagonal the returning quadratic visits (1, 1) twice. Leave the event
/// unresolved with no isolated hits or interior cuts.
#[test]
fn line_quadratic_bezier_arrangement_keeps_general_nonmonotone_overlap_unknown() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 4), p(0, 0));
    let line = strict_segment!(p(1, 1), p(3, 3));

    let report =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap();

    assert_eq!(
        report.events[0].class,
        LineQuadraticBezierIntersectionClass::Unknown
    );
    assert!(report.events[0].intersection.intersections.is_empty());
    assert_eq!(report.line_breakpoints[0].len(), 2);
    assert_eq!(report.bezier_breakpoints[0].len(), 2);
}

/// A point segment supplies no parameter direction. Identify the offending line before
/// scheduling quadratic events.
#[test]
fn line_quadratic_bezier_arrangement_rejects_degenerate_line_order() {
    let curve = QuadraticBezier::new(p(0, 0), p(4, 8), p(8, 0));
    let line = strict_segment!(p(2, 3), p(2, 3));

    let err =
        arrange_line_segments_with_quadratic_beziers(&[line], &[curve], PredicatePolicy::STRICT)
            .unwrap_err();

    assert_eq!(
        err,
        hyperpath::LineQuadraticBezierArrangementError::DegenerateLine { line: 0 }
    );
}
