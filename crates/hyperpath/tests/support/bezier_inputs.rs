//! Source-coordinate checks shared by the Bézier fuzz target and fixed regressions.

use super::routing_inputs::{p, positive, r, rq, signed};
use hyperlimit::{PredicatePolicy, compare_reals};
use hyperpath::{
    BezierParameter, CubicBezier, CurveArrangementCellFaceClass, LinePathSegment, QuadraticBezier,
    RationalQuadraticBezier, arrange_cubic_beziers, arrange_line_segments_with_quadratic_beziers,
    arrange_quadratic_beziers, arrange_rational_quadratic_beziers,
    intersect_axis_aligned_line_quadratic_bezier,
    intersect_axis_aligned_line_rational_quadratic_bezier,
};
use std::cmp::Ordering;

/// Decode one interior tenth, two polynomial curves sharing their endpoints,
/// and a separate conic with unit endpoint weights. The fuzz entry point
/// filters short inputs. Reject a truncated regression seed here so it
/// cannot silently skip all three checks.
pub(super) fn check(data: &[u8]) {
    assert!(data.len() >= 18, "incomplete Bézier fixture");
    let t = BezierParameter::new(positive(data[0], 9), 10).unwrap();
    quadratic_split(data, t);
    cubic_split(data, t);
    conic_split(data, t);
}

/// Verify both restrictions, contact ordinates and strict source order.
/// A point has no line ordering and must be rejected by the mixed scheduler.
fn quadratic_split(data: &[u8], t: BezierParameter) {
    let quadratic = QuadraticBezier::new(
        p(signed(data[1]), signed(data[2])),
        p(signed(data[3]), signed(data[4])),
        p(signed(data[5]), signed(data[6])),
    );
    let q_report = arrange_quadratic_beziers(
        std::slice::from_ref(&quadratic),
        &[vec![t]],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(q_report.fragments.len(), 2);
    assert_eq!(q_report.fragments[0].curve.start(), quadratic.start());
    assert_eq!(q_report.fragments[0].curve.end(), &quadratic.eval(t));
    assert_eq!(q_report.fragments[1].curve.start(), &quadratic.eval(t));
    assert_eq!(q_report.fragments[1].curve.end(), quadratic.end());
    assert_eq!(
        q_report.cell_graph.half_edges.len(),
        q_report.cell_graph.edges.len() * 2
    );
    assert!(q_report.cell_graph.faces.is_empty());

    let horizontal = LinePathSegment::new(
        p(signed(data[1]), signed(data[2])),
        p(signed(data[5]), signed(data[2])),
        PredicatePolicy::STRICT,
    )
    .expect("strict fuzz segment");
    let intersection_report = intersect_axis_aligned_line_quadratic_bezier(
        &horizontal,
        &quadratic,
        PredicatePolicy::STRICT,
    );
    for event in &intersection_report.intersections {
        assert_eq!(
            compare_reals(
                &event.point.y,
                &horizontal.start().y,
                PredicatePolicy::STRICT
            )
            .value(),
            Some(Ordering::Equal)
        );
    }
    let mixed_report = arrange_line_segments_with_quadratic_beziers(
        std::slice::from_ref(&horizontal),
        std::slice::from_ref(&quadratic),
        PredicatePolicy::STRICT,
    );
    if data[1] == data[5] {
        assert_eq!(
            mixed_report.unwrap_err(),
            hyperpath::LineQuadraticBezierArrangementError::DegenerateLine { line: 0 }
        );
    } else {
        let mixed_report = mixed_report.unwrap();
        assert_eq!(mixed_report.events.len(), 1);
        assert_eq!(
            mixed_report.cell_graph.half_edges.len(),
            mixed_report.cell_graph.edges.len() * 2
        );
        for window in mixed_report.bezier_breakpoints[0].windows(2) {
            assert_eq!(
                compare_reals(
                    &window[0].parameter,
                    &window[1].parameter,
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(Ordering::Less)
            );
        }
    }
}

/// Check both restrictions and the two face walks of any closed portion.
/// A split can return to either endpoint of an otherwise open cubic.
fn cubic_split(data: &[u8], t: BezierParameter) {
    let cubic = CubicBezier::new(
        p(signed(data[1]), signed(data[2])),
        p(signed(data[7]), signed(data[8])),
        p(signed(data[9]), signed(data[10])),
        p(signed(data[5]), signed(data[6])),
    );
    let c_report = arrange_cubic_beziers(
        std::slice::from_ref(&cubic),
        &[vec![t]],
        PredicatePolicy::STRICT,
    )
    .unwrap();
    assert_eq!(c_report.fragments.len(), 2);
    assert_eq!(c_report.fragments[0].curve.start(), cubic.start());
    assert_eq!(c_report.fragments[0].curve.end(), &cubic.eval(t));
    assert_eq!(c_report.fragments[1].curve.start(), &cubic.eval(t));
    assert_eq!(c_report.fragments[1].curve.end(), cubic.end());
    assert_eq!(
        c_report.cell_graph.half_edges.len(),
        c_report.cell_graph.edges.len() * 2
    );
    let area = cubic_loop_area(data, t.numerator());
    if area == r(0) {
        assert!(c_report.cell_graph.faces.is_empty());
    } else {
        let faces = &c_report.cell_graph.faces;
        assert_eq!(faces.len(), 2);
        for (class, expected) in [
            (CurveArrangementCellFaceClass::Bounded, area.clone()),
            (CurveArrangementCellFaceClass::Exterior, -area),
        ] {
            assert_eq!(
                faces
                    .iter()
                    .find(|face| face.class == class)
                    .unwrap()
                    .signed_area_twice,
                expected
            );
        }
    }
}

/// Twice the absolute area of a closed cubic is 3/10 of the absolute
/// determinant of its two interior controls relative to the base point.
/// Restricting to a prefix of length k/10 multiplies that determinant by
/// (k/10)³. Reverse the controls for a suffix. Signed bytes and tenths keep
/// the integer numerator below 3 × 2 × 255² × 1000.
fn cubic_loop_area(data: &[u8], k: i64) -> hyperreal::Real {
    let coords = |i: usize| [signed(data[i]), signed(data[i + 1])];
    let [a, b, c, d] = [1, 7, 9, 5].map(coords);
    let u = 10 - k;
    let meets = |base: [i64; 2]| {
        (0..2).all(|i| {
            u.pow(3) * a[i] + 3 * u * u * k * b[i] + 3 * u * k * k * c[i] + k.pow(3) * d[i]
                == 1000 * base[i]
        })
    };
    let (base, scale) = if a == d {
        (a, 1000)
    } else if meets(a) {
        (a, k.pow(3))
    } else if meets(d) {
        (d, u.pow(3))
    } else {
        return r(0);
    };
    let det = (b[0] - base[0]) * (c[1] - base[1]) - (b[1] - base[1]) * (c[0] - base[0]);
    rq(3 * scale * det.abs(), 10_000)
}

/// Check the velocity using the pairwise control differences and
/// integer Bernstein weights scaled by 100. With signed bytes, weights
/// up to 15 and tenths, each numerator fits comfortably in i64.
/// Count edges using the homogeneous split point. Each half with coincident
/// endpoints can only retrace a line or stay stationary. Both parameter
/// fragments must survive even when only one half yields a graph edge.
fn conic_split(data: &[u8], t: BezierParameter) {
    let k = t.numerator();
    let u = 10 - k;
    let w = i64::from(data[11] % 16);
    let same = |base: usize| {
        (0..2).all(|i| {
            u * u * signed(data[12 + i])
                + 2 * w * u * k * signed(data[14 + i])
                + k * k * signed(data[16 + i])
                == (u * u + 2 * w * u * k + k * k) * signed(data[base + i])
        })
    };
    let edge_count = usize::from(!same(12)) + usize::from(!same(16));
    let weight = r(w);
    let conic = RationalQuadraticBezier::new(
        p(signed(data[12]), signed(data[13])),
        p(signed(data[14]), signed(data[15])),
        p(signed(data[16]), signed(data[17])),
        weight,
        PredicatePolicy::STRICT,
    )
    .unwrap();
    let denominator = u * u + 2 * w * u * k + k * k;
    let velocity = |i: usize| {
        let [a, b, c] = [12, 14, 16].map(|base| signed(data[base + i]));
        let pairs = w * u * u * (b - a) + u * k * (c - a) + w * k * k * (c - b);
        rq(200 * pairs, denominator * denominator)
    };
    let derivative = conic.derivative(t).unwrap();
    assert_eq!(derivative.x, velocity(0));
    assert_eq!(derivative.y, velocity(1));
    let conic_horizontal = LinePathSegment::new(
        p(signed(data[12]), signed(data[13])),
        p(signed(data[16]), signed(data[13])),
        PredicatePolicy::STRICT,
    )
    .expect("strict fuzz segment");
    let conic_intersection_report = intersect_axis_aligned_line_rational_quadratic_bezier(
        &conic_horizontal,
        &conic,
        PredicatePolicy::STRICT,
    );
    for event in &conic_intersection_report.intersections {
        assert_eq!(
            compare_reals(
                &event.point.y,
                &conic_horizontal.start().y,
                PredicatePolicy::STRICT
            )
            .value(),
            Some(Ordering::Equal)
        );
    }
    let r_report =
        arrange_rational_quadratic_beziers(&[conic], &[vec![t]], PredicatePolicy::STRICT).unwrap();
    assert_eq!(r_report.fragments.len(), 2);
    assert_eq!(r_report.cell_graph.edges.len(), edge_count);
    assert_eq!(
        r_report.cell_graph.half_edges.len(),
        r_report.cell_graph.edges.len() * 2
    );
    assert_eq!(
        r_report.fragments[0].end_control,
        r_report.fragments[1].start_control
    );
}
