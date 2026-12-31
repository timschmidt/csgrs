//! Consumer controls for retained support bounds and promoted planar mesh helpers.
//!
//! Small integer/rational fixtures exercise witness indices, a changed-vertex
//! refresh, source replay, projected constructions, and selected contact labels.
//! The support fixture requires certified construction, refresh and replay;
//! policy permission alone is not evidence of terminal approximation.

use hyperlimit::{
    CoplanarProjection, PlaneSide, Point2, Point3, SupportDopAxis3, SupportDopValidationError,
    TriangleLocation, TrianglePlaneRelation, WitnessedSupportDop3,
    classify_point_projected_triangle3, classify_triangle_against_oriented_plane,
    compare_ccw_turns2, midpoint3, point_at_projected_line_crossing3,
    projected_polygon_area2_value, projected_vector3,
};
use hyperreal::{Rational, Real};

/// Shared assertion for decisions discharged without terminal approximation.
#[path = "support/certified.rs"]
mod receipt;
use receipt::certified;

/// Approximation-permitted policy shared by the finite helper fixtures.
const APPROX: hyperlimit::PredicatePolicy = hyperlimit::PredicatePolicy::APPROXIMATE_512;

/// Convert an integer fixture coordinate exactly to Real.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Construct an exact rational fixture value, requiring a nonzero denominator.
fn q(num: i64, den: u64) -> Real {
    Real::from(Rational::fraction(num, den).expect("test rational denominator is nonzero"))
}

/// Build a spatial fixture point from exact integer coordinates.
fn p3(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Build a planar fixture point from exact integer coordinates.
fn p2(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Check orthogonal support witnesses, conversion, one vertex refresh, and zero-axis rejection.
///
/// The three-point fixture asserts x/y witness indices, converted x witnesses,
/// changed-vertex/axis counts, and the refreshed x maximum at six, with source
/// validation before and after mutation. It does not assert all z ties, the
/// number of scanned vertices or refresh complexity.
#[test]
fn witnessed_support_dop_builds_replays_and_refreshes() {
    let mut points = vec![p3(0, 0, 0), p3(4, 1, 0), p3(-2, 3, 0)];
    let axes = SupportDopAxis3::orthogonal_axes();

    let mut dop = certified(WitnessedSupportDop3::build(&points, &axes, None, APPROX)).unwrap();

    assert_eq!(dop.vertex_count, points.len());
    assert_eq!(dop.slabs[0].min.vertex, 2);
    assert_eq!(dop.slabs[0].max.vertex, 1);
    assert_eq!(dop.slabs[1].min.vertex, 0);
    assert_eq!(dop.slabs[1].max.vertex, 2);
    certified(dop.replay(&points, APPROX)).unwrap();

    let classifier = dop.to_support_dop3().unwrap();
    assert_eq!(classifier.slabs()[0].min_witness, Some(2));
    assert_eq!(classifier.slabs()[0].max_witness, Some(1));

    points[1] = p3(6, 1, 0);
    let report = certified(dop.refresh(&points, &[1], APPROX)).unwrap();

    assert_eq!(report.changed_vertices, 1);
    assert_eq!(report.axis_count, axes.len());
    assert_eq!(dop.slabs[0].max.vertex, 1);
    assert_eq!(dop.slabs[0].max.distance, r(6));
    certified(dop.replay(&points, APPROX)).unwrap();

    assert_eq!(
        certified(WitnessedSupportDop3::build(
            &points,
            &[SupportDopAxis3::new([0, 0, 0])],
            None,
            APPROX
        ))
        .unwrap_err(),
        SupportDopValidationError::ZeroAxis
    );
}

/// Check oriented-plane side labels, indexed replay, and a mixed-side query.
///
/// For the authored XY plane order, positive z is Below under the orientation
/// convention. The second query retains On/Below/Above and reduces to Straddling;
/// only the first query receives indexed source replay.
#[test]
fn triangle_plane_classifier_retains_sides_and_replays_sources() {
    let points = [
        p3(0, 0, 0),
        p3(1, 0, 0),
        p3(0, 1, 0),
        p3(0, 0, 2),
        p3(1, 0, 2),
        p3(0, 1, 2),
        p3(0, 0, -1),
    ];

    let above_query = classify_triangle_against_oriented_plane(
        [&points[0], &points[1], &points[2]],
        [&points[3], &points[4], &points[5]],
        APPROX,
    );
    assert_eq!(
        certified(above_query.relation),
        TrianglePlaneRelation::StrictlyBelow
    );
    assert_eq!(
        above_query.vertex_sides.map(certified),
        [PlaneSide::Below; 3]
    );
    above_query.validate().unwrap();
    above_query
        .validate_against_sources(&points, [0, 1, 2], [3, 4, 5], APPROX)
        .unwrap();

    let straddling = classify_triangle_against_oriented_plane(
        [&points[0], &points[1], &points[2]],
        [&points[0], &points[3], &points[6]],
        APPROX,
    );
    assert_eq!(
        certified(straddling.relation),
        TrianglePlaneRelation::Straddling
    );
    assert_eq!(
        straddling.vertex_sides.map(certified),
        [PlaneSide::On, PlaneSide::Below, PlaneSide::Above]
    );
    straddling.validate().unwrap();
}

/// Check exact rational expectations for a rectangle and selected projected queries.
///
/// Assert doubled XY area 24, diagonal midpoint `(2, 3/2, 0)`, vector `(4, 3)`,
/// an inside point label, a crossing at `(2, 0, 0)`, and upper-before-lower CCW turn
/// order. These value assertions do not inspect the point-location receipt or
/// cover skew 3D geometry and unresolved decisions.
#[test]
fn projected_planar_helpers_cover_area_turns_and_intersections() {
    let square = vec![p3(0, 0, 0), p3(4, 0, 0), p3(4, 3, 0), p3(0, 3, 0)];
    assert_eq!(
        projected_polygon_area2_value(&square, CoplanarProjection::Xy).abs(),
        r(24)
    );

    let midpoint = midpoint3(&square[0], &square[2]);
    assert_eq!(midpoint, Point3::new(r(2), q(3, 2), r(0)));
    assert_eq!(
        projected_vector3(&square[0], &square[2], CoplanarProjection::Xy),
        p2(4, 3)
    );
    assert_eq!(
        classify_point_projected_triangle3(
            &Point3::new(r(2), r(1), r(0)),
            [&square[0], &square[1], &square[2]],
            CoplanarProjection::Xy,
            APPROX
        )
        .value(),
        Some(TriangleLocation::Inside)
    );

    let intersection = certified(point_at_projected_line_crossing3(
        &p3(0, 0, 0),
        &p3(4, 0, 0),
        &p3(2, -1, 0),
        &p3(2, 1, 0),
        CoplanarProjection::Xy,
        APPROX,
    ))
    .unwrap();
    assert_eq!(intersection, p3(2, 0, 0));

    assert_eq!(
        certified(compare_ccw_turns2(&p2(1, 0), &p2(0, 1), &p2(0, -1), APPROX)),
        Some(core::cmp::Ordering::Less)
    );
}

/// The old benchmark used a vertical segment whose XY image is one point.
/// Check its refusal independently from an asymmetric crossing with a skew
/// spatial support, then verify the first-axis and fallback midpoint paths.
#[test]
fn projected_ratios_separate_collapse_from_a_unique_crossing() {
    use hyperlimit::{PredicatePolicy, projected_line_parameter3, projected_segment_parameter3};
    #[cfg(feature = "dispatch-trace")]
    use hyperreal::dispatch_trace as trace;

    let a = p3(0, 0, 0);
    let b = p3(4, 0, 0);
    let u = p3(2, -1, 4);
    let v = p3(2, 2, 7);
    let xy = CoplanarProjection::Xy;
    for policy in [PredicatePolicy::STRICT, APPROX] {
        let check = || {
            assert_eq!(
                certified(projected_line_parameter3(
                    &p3(0, 0, -1),
                    &p3(0, 0, 1),
                    &a,
                    &b,
                    xy,
                    policy
                )),
                Err(hyperreal::Problem::DivideByZero)
            );
            assert_eq!(
                certified(projected_line_parameter3(&u, &v, &a, &b, xy, policy)),
                Ok(q(1, 3))
            );
            assert_eq!(
                certified(point_at_projected_line_crossing3(
                    &u, &v, &a, &b, xy, policy
                )),
                Ok(p3(2, 0, 5))
            );
            assert_eq!(
                certified(projected_segment_parameter3(
                    &p3(2, 0, 0),
                    &a,
                    &b,
                    xy,
                    policy
                )),
                Ok(q(1, 2))
            );
            assert_eq!(
                certified(projected_segment_parameter3(
                    &p3(0, 2, 0),
                    &a,
                    &p3(0, 4, 0),
                    xy,
                    policy
                )),
                Ok(q(1, 2))
            );
        };
        #[cfg(feature = "dispatch-trace")]
        {
            trace::reset();
            trace::with_recording(check);
            let counts = trace::take_trace();
            assert_eq!(
                counts.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                6
            );
            assert_eq!(
                counts.operation_count("hyperlimit", "resolve_real_sign_direct"),
                6
            );
            assert_eq!(
                counts.path_count("real", "inverse_ref", "prechecked-one"),
                4
            );
        }
        #[cfg(not(feature = "dispatch-trace"))]
        check();

        // Reversing the first support sends t to 1-t. Both endpoints
        // below have positive y, so the last construction extrapolates.
        assert_eq!(
            certified(projected_line_parameter3(&v, &u, &a, &b, xy, policy)),
            Ok(q(2, 3))
        );
        let w = p3(2, 3, 8);
        assert_eq!(
            certified(projected_line_parameter3(&v, &w, &a, &b, xy, policy)),
            Ok(r(-2))
        );
        assert_eq!(
            certified(point_at_projected_line_crossing3(
                &v, &w, &a, &b, xy, policy
            )),
            Ok(p3(2, 0, 5))
        );
    }
}

/// Eight directions in angular order give an integer oracle for every cut
/// and pair. Changing the vector lengths must preserve the order and ties.
#[test]
fn turns_wrap_at_the_base_and_reject_collapsed_directions() {
    use hyperlimit::PredicatePolicy;
    let rays = [
        (1, 0),
        (1, 1),
        (0, 1),
        (-1, 1),
        (-1, 0),
        (-1, -1),
        (0, -1),
        (1, -1),
    ];
    let zero = projected_vector3(&p3(1, 2, 0), &p3(1, 2, 5), CoplanarProjection::Xy);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        for (start, &(x, y)) in rays.iter().enumerate() {
            let base = p2(x, y);
            let rank = |index: usize| (index + rays.len() - start) % rays.len();
            for (i, &(lx, ly)) in rays.iter().enumerate() {
                let left = p2(2 * lx, 2 * ly);
                for (j, &(rx, ry)) in rays.iter().enumerate() {
                    let right = p2(3 * rx, 3 * ry);
                    assert_eq!(
                        certified(compare_ccw_turns2(&base, &left, &right, policy)),
                        Some(rank(i).cmp(&rank(j))),
                        "base {start}, left {i}, right {j}"
                    );
                }
            }
            for [b, l, r] in [
                [&zero, &base, &base],
                [&base, &zero, &base],
                [&base, &base, &zero],
            ] {
                assert_eq!(certified(compare_ccw_turns2(b, l, r, policy)), None);
            }
        }
    }
}

/// Count the cross and dot comparisons for different halves, the same
/// half, opposite rays and a tie. No separate vector-length test is needed.
#[cfg(feature = "dispatch-trace")]
#[test]
fn turn_comparisons_keep_the_rational_dispatch_sequence() {
    use core::cmp::Ordering::{Equal, Less};
    use hyperlimit::PredicatePolicy;
    use hyperreal::dispatch_trace as trace;
    let east = p2(1, 0);
    let west = p2(-1, 0);
    let north = p2(0, 1);
    let south = p2(0, -1);
    let northeast = p2(1, 1);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        trace::reset();
        trace::with_recording(|| {
            for (left, right, expected) in [
                (&north, &south, Less),
                (&northeast, &north, Less),
                (&east, &west, Less),
                (&north, &north, Equal),
            ] {
                assert_eq!(
                    certified(compare_ccw_turns2(&east, left, right, policy)),
                    Some(expected)
                );
            }
        });
        let calls = trace::take_trace();
        assert_eq!(
            calls.path_count("hyperlimit", "compare_reals", "exact-rational"),
            12
        );
        assert_eq!(calls.operation_count("hyperlimit", "compare_reals"), 12);
        assert_eq!(calls.path_count("real", "mul", "exact-rational"), 24);
        assert_eq!(calls.path_count("real", "sub", "same-symbolic-basis"), 10);
        assert_eq!(calls.path_count("real", "add", "same-symbolic-basis"), 2);
    }
}

/// Dropping the unused coordinate preserves the chosen coordinate order.
/// Reversing traversal changes the sign. Self-crossing lobes can cancel.
#[test]
fn projected_magnitudes_use_algebraic_area_in_each_plane() {
    use CoplanarProjection::{Xy, Xz, Yz};
    for plane in [Xy, Xz, Yz] {
        let project = |(x, y)| match plane {
            Xy => p3(x, y, 9),
            Xz => p3(x, 9, y),
            Yz => p3(9, x, y),
        };
        let mut ring = [(0, 0), (0, 3), (4, 0)].map(project);
        for expected in [-12, 12] {
            let area = projected_polygon_area2_value(&ring, plane);
            assert_eq!(area, r(expected));
            assert_eq!(area.abs(), r(12));
            ring.reverse();
        }
        let bow = [(0, 0), (4, 3), (0, 3), (4, 0)].map(project);
        for walk in [&bow[..], &bow[..2], &bow[..1], &bow[..0]] {
            assert_eq!(projected_polygon_area2_value(walk, plane).abs(), r(0));
        }
    }
}
