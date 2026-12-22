//! Retry exact plane sections after storage failures during graph construction and assembly.

use super::*;
use crate::reservation::with_refused_reservation;
use hypercurve::HomogeneousControl2;

/// The xy plane and a height graph over `[0, 2]²`. A spline
/// changes the chart to `[2, 6] × [−3, 5]` without moving the surface.
fn carriers([a, b, c, d]: [i32; 4], spline: bool) -> (Surface, Surface) {
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let points = vec![vec![p(0, 0, a), p(2, 0, b)], vec![p(0, 2, c), p(2, 2, d)]];
    // Unequal weights on flat nets keep the query off the translation path.
    let weights = if [b, c, d] == [a; 3] {
        vec![vec![r(1), r(2)], vec![r(3), r(4)]]
    } else {
        vec![vec![r(1); 2]; 2]
    };
    let patch = if spline {
        Surface::nurbs(
            1,
            1,
            points,
            weights,
            vec![r(2), r(2), r(6), r(6)],
            vec![r(-3), r(-3), r(5), r(5)],
        )
        .unwrap()
    } else {
        Surface::rational_bezier(points, weights).unwrap()
    };
    (plane, patch)
}

/// The rejected buffer must stop both operand orders. The polynomial
/// fallback cannot replace exhaustion with another representation.
fn refuse<T>(plane: &Surface, patch: &Surface, skip: usize) {
    for (first, second) in [(plane, patch), (patch, plane)] {
        let error =
            with_refused_reservation::<T, _>(skip, || first.intersect_surface(second)).unwrap_err();
        assert_eq!(error, GeometryError::Numeric(hyperreal::Problem::Exhausted));
    }
}

/// Two opposite zero controls give distinct spatial points in row order.
#[test]
fn bilinear_opposite_point_storage() {
    let (plane, patch) = carriers([0, 1, 1, 0], false);
    refuse::<GeometricPoint3>(&plane, &patch, 0);
    let SurfaceSurfaceIntersection::Points(points) = plane.intersect_surface(&patch).unwrap()
    else {
        panic!()
    };
    assert_eq!(points.len(), 2);
    assert_eq!(points[0].try_coordinates(), Some(&p(0, 0, 0)));
    assert_eq!(points[1].try_coordinates(), Some(&p(2, 2, 0)));
}

/// Exercise the two boundary rulings of uv = 0 and the two interior
/// rulings of (1−2u)(1−2v) = 0. The horizontal line comes first.
#[test]
fn bilinear_ruling_storage() {
    for (heights, k) in [([0, 0, 0, 1], 0), ([1, -1, -1, 1], 1)] {
        let (plane, patch) = carriers(heights, false);
        for i in 0..2 {
            refuse::<Vec<Point3>>(&plane, &patch, i);
            refuse::<Vec<Real>>(&plane, &patch, i);
        }
        for i in 0..4 {
            refuse::<Point3>(&plane, &patch, i);
            refuse::<Real>(&plane, &patch, i);
        }
        refuse::<SurfaceIntersectionCurve>(&plane, &patch, 0);
        let SurfaceSurfaceIntersection::Curves(lines) = patch.intersect_surface(&plane).unwrap()
        else {
            panic!()
        };
        assert_eq!(lines.len(), 2);
        for (i, start, end) in [(0, p(0, k, 0), p(2, k, 0)), (1, p(k, 0, 0), p(k, 2, 0))] {
            assert_points_equal(&lines[i].curve().start().unwrap(), &start);
            assert_points_equal(&lines[i].curve().end().unwrap(), &end);
        }
    }
}

/// The origin is isolated from the positive branch of u + v − 3uv.
/// Dropping either the point or the branch would change the section.
#[test]
fn bilinear_mixed_storage() {
    let (plane, patch) = carriers([0, 1, 1, -1], true);
    refuse::<GeometricPoint3>(&plane, &patch, 0);
    // First the branch list, then the mixed result beside the point.
    for i in 0..2 {
        refuse::<SurfaceIntersectionCurve>(&plane, &patch, i);
    }
    let SurfaceSurfaceIntersection::Components(parts) = plane.intersect_surface(&patch).unwrap()
    else {
        panic!()
    };
    assert_eq!(parts.points().len(), 1);
    assert_eq!(parts.points()[0].try_coordinates(), Some(&Point3::origin()));
    assert_eq!(parts.surface_curves().len(), 1);
    let branch = parts.surface_curves()[0].curve();
    assert_points_equal(&branch.start().unwrap(), &p(2, 1, 0));
    assert_points_equal(&branch.end().unwrap(), &p(1, 2, 0));
}

/// At v = 1/2 the residual 3 − 8(u + v) + 16uv is −1. The two
/// retained intervals terminate at v = 3/8 and resume at v = 5/8.
/// Fail the cut array, then the two polynomial images and their list.
#[test]
fn bilinear_pole_storage() {
    let (plane, patch) = carriers([3, -5, -5, 3], false);
    refuse::<Real>(&plane, &patch, 0);
    refuse::<SurfaceIntersectionCurve>(&plane, &patch, 0);
    for i in 0..2 {
        refuse::<HomogeneousControl2>(&plane, &patch, i);
        refuse::<Point3>(&plane, &patch, i);
        refuse::<Real>(&plane, &patch, i + 1);
    }
    let SurfaceSurfaceIntersection::Curves(branches) = plane.intersect_surface(&patch).unwrap()
    else {
        panic!()
    };
    assert_eq!(branches.len(), 2);
    assert_points_equal(
        &branches[0].curve().end().unwrap(),
        &Point3::new(r(0), q(3, 4), r(0)),
    );
    assert_points_equal(
        &branches[1].curve().start().unwrap(),
        &Point3::new(r(2), q(5, 4), r(0)),
    );
}

/// The original chart has u = 2 + 4s, v = −3 + 8t. A refusal on
/// either remap must discard all staged native chart updates.
#[test]
fn bilinear_knot_storage() {
    let (plane, patch) = carriers([3, -5, -5, 3], true);
    for i in 2..4 {
        refuse::<HomogeneousControl2>(&plane, &patch, i);
    }
    let SurfaceSurfaceIntersection::Curves(branches) = patch.intersect_surface(&plane).unwrap()
    else {
        panic!()
    };
    assert_eq!(branches.len(), 2);
    for (i, t, u, v) in [
        (0, 0, q(7, 2), -3),
        (0, 1, r(2), 0),
        (1, 0, r(6), 2),
        (1, 1, q(9, 2), 5),
    ] {
        let uv = represented_test_surface_parameter(
            branches[i].first_pcurve().point_at(&r(t).into()).unwrap(),
        );
        assert_eq!(uv, Point2::new(u, r(v)));
        assert_points_equal(
            &branches[i].curve().evaluate_real(&r(t)).unwrap(),
            &patch.evaluate_real(&uv).unwrap(),
        );
    }
}

/// Count the strict comparisons for each section shape, including
/// both operand orders and both enclosing policy choices.
#[cfg(feature = "dispatch-trace")]
#[test]
fn bilinear_dispatch() {
    use hyperreal::dispatch_trace;
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        hypercurve::evaluate_under(policy, || {
            for (heights, spline, expected) in [
                ([0, 1, 1, 0], false, 23),
                ([0, 0, 0, 1], false, 42),
                ([1, -1, -1, 1], false, 60),
                ([0, 1, 1, -1], true, 76),
                ([3, -5, -5, 3], false, 92),
                ([3, -5, -5, 3], true, 92),
                ([1, -1, 1, 1], false, 66),
                ([1, 1, 1, -1], true, 64),
                ([1, -1, 2, 1], false, 47),
                ([0, 0, 0, 0], false, 6),
                ([1, 1, 1, 1], true, 6),
            ] {
                let (plane, patch) = carriers(heights, spline);
                for (first, second) in [(&plane, &patch), (&patch, &plane)] {
                    let run = || first.intersect_surface(second);
                    run().unwrap();
                    dispatch_trace::reset();
                    dispatch_trace::with_recording(run).unwrap();
                    let trace = dispatch_trace::take_trace();
                    let count = trace.path_count("hyperlimit", "compare_reals", "exact-rational");
                    assert_eq!(count, expected, "{policy:?} {heights:?} spline={spline}");
                }
            }
        })
        .certified()
        .unwrap();
    }
}

/// Exhaust the 81 corner sign patterns with residuals −1, 0 and 1.
/// Product weights give x = 6u/(1+u), y = 12v/(1+2v), so the
/// section's boundary images are integers even at an edge midpoint.
#[test]
fn bilinear_weighted_sign_patterns() {
    let plane = Surface::plane(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    for code in 0..81 {
        let signs: [i32; 4] = std::array::from_fn(|i| (code / 3_i32.pow(i as u32)) % 3 - 1);
        let corner = |i: usize| p(3 * (i as i32 % 2), 4 * (i as i32 / 2), 0);
        let mut points: [Point3; 4] = std::array::from_fn(corner);
        for (i, weight) in [1, 2, 3, 6].into_iter().enumerate() {
            points[i].z = q(signs[i].into(), weight);
        }
        let patch = Surface::rational_bezier(
            vec![points[..2].to_vec(), points[2..].to_vec()],
            vec![vec![r(1), r(2)], vec![r(3), r(6)]],
        )
        .unwrap();
        let result = plane.intersect_surface(&patch).unwrap();
        if signs == [0; 4] {
            assert!(matches!(
                result,
                SurfaceSurfaceIntersection::ContainedSurface(SurfaceIntersectionOperand::Second)
            ));
            continue;
        }
        let mut isolated = Vec::new();
        let mut ends = Vec::new();
        for i in 0..4 {
            if signs[i] != 0 {
                continue;
            }
            // Count both incident edge ends at the bend of an L.
            match (signs[i ^ 1], signs[i ^ 2]) {
                (0, 0) => ends.extend([corner(i), corner(i)]),
                (a, b) if a == b => isolated.push(corner(i)),
                _ => ends.push(corner(i)),
            }
        }
        // Opposite signs cut an edge halfway. If its opposite edge
        // vanishes identically the crossing ruling reaches that midpoint too.
        for (i, j, flip, midpoint) in [
            (0, 1, 2, p(2, 0, 0)),
            (2, 3, 2, p(2, 4, 0)),
            (0, 2, 1, p(0, 3, 0)),
            (1, 3, 1, p(3, 3, 0)),
        ] {
            if signs[i] * signs[j] < 0
                || (signs[i] == 0 && signs[j] == 0 && signs[i ^ flip] * signs[j ^ flip] < 0)
            {
                ends.push(midpoint);
            }
        }
        let consume = |expected: &mut Vec<Point3>, point: &Point3| {
            let index = expected
                .iter()
                .position(|other| other == point)
                .unwrap_or_else(|| panic!("{signs:?} unexpected {point:?}"));
            expected.swap_remove(index);
        };
        let (hits, branches): (&[GeometricPoint3], &[SurfaceIntersectionCurve]) = match &result {
            SurfaceSurfaceIntersection::None => (&[], &[]),
            SurfaceSurfaceIntersection::Point(hit) => (std::slice::from_ref(hit.as_ref()), &[]),
            SurfaceSurfaceIntersection::Points(hits) => (hits, &[]),
            SurfaceSurfaceIntersection::Curve(curve) => (&[], std::slice::from_ref(curve.as_ref())),
            SurfaceSurfaceIntersection::Curves(curves) => (&[], curves),
            SurfaceSurfaceIntersection::Components(parts) => {
                assert!(parts.curves().is_empty());
                (parts.points(), parts.surface_curves())
            }
            _ => panic!("{signs:?} unexpected relation {result:?}"),
        };
        for hit in hits {
            consume(&mut isolated, hit.try_coordinates().unwrap());
        }
        for branch in branches {
            consume(&mut ends, &branch.curve().start().unwrap());
            consume(&mut ends, &branch.curve().end().unwrap());
        }
        assert!(
            isolated.is_empty() && ends.is_empty(),
            "{signs:?} missing {isolated:?} or {ends:?}"
        );
    }
}
