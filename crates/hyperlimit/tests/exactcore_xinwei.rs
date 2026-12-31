//! Rational distance regressions for a 3D box-shell bound and a collapsed triangle.
//!
//! Check the exact rational distance kernel under both policies and all
//! six vertex permutations. The fixtures exercise the primitive comparison
//! used to reason about box radii, without running a subdivision planner.

use core::cmp::Ordering;

use hyperlimit::{
    Certainty, Escalation, Point3, PredicateOutcome, PredicatePolicy,
    compare_point_triangle3_distance_squared,
};
use hyperreal::Real;

/// Construct a rational scalar by exact division, requiring a nonzero denominator.
fn r(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).expect("nonzero denominator")
}

/// Construct a point from three signed numerator/denominator pairs.
fn p3(x: (i32, i32), y: (i32, i32), z: (i32, i32)) -> Point3 {
    Point3::new(r(x.0, x.1), r(y.0, y.1), r(z.0, z.1))
}

/// Require the same exact arithmetic receipt under rotations and reversal.
/// Each threshold is a squared distance measured from the diagonal point `(t,t,t)`.
fn check_distance(t: i32, vertices: &[Point3; 3], thresholds: &[(Real, Ordering)]) {
    let query = p3((t, 1), (t, 1), (t, 1));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for i in 0..3 {
            let a = &vertices[i];
            let b = &vertices[(i + 1) % 3];
            let c = &vertices[(i + 2) % 3];
            for (b, c) in [(b, c), (c, b)] {
                for (threshold, expected) in thresholds {
                    assert_eq!(
                        compare_point_triangle3_distance_squared(
                            &query, a, b, c, threshold, policy
                        ),
                        PredicateOutcome::decided(*expected, Certainty::Exact, Escalation::Exact),
                        "{policy:?} t={t} at {threshold:?} for {a:?}, {b:?}, {c:?}"
                    );
                }
            }
        }
    }
}

/// Compare the origin/triangle squared distance against two, 25/12 and three.
///
/// All vertices lie on `x+y+z=5/2`; their centroid `(5/6,5/6,5/6)` is the origin's
/// orthogonal projection and lies in the triangle. Its squared norm is `25/12`.
#[test]
fn three_dimensional_box_shell_uses_the_full_diagonal_radius() {
    // Compare the squared 2D and 3D corner radii (2 and 3) of boxes with
    // unit half-widths. The exact squared distance 25/12 lies between them.
    let a = p3((17, 6), (-7, 6), (5, 6));
    let b = p3((5, 6), (17, 6), (-7, 6));
    let c = p3((-7, 6), (5, 6), (17, 6));
    check_distance(
        0,
        &[a, b, c],
        &[
            (Real::from(2), Ordering::Greater),
            (r(25, 12), Ordering::Equal),
            (Real::from(3), Ordering::Less),
        ],
    );
}

/// Each cube in the planner regression contains colliding and free centers.
///
/// Cyclic permutation puts the centroid on the diagonal. It is the projection
/// of every diagonal query onto the triangle plane. For a coordinate sum
/// `s`, the squared distance from `(t,t,t)` is `(s - 3t)^2 / 3`.
#[test]
fn diagonal_motion_crosses_both_sphere_contact_thresholds() {
    let outer = [
        p3((4, 1), (-1, 1), (5, 4)),
        p3((5, 4), (4, 1), (-1, 1)),
        p3((-1, 1), (5, 4), (4, 1)),
    ];
    check_distance(
        0,
        &outer,
        &[(r(289, 48), Ordering::Equal), (1.into(), Ordering::Greater)],
    );
    check_distance(
        1,
        &outer,
        &[(r(25, 48), Ordering::Equal), (1.into(), Ordering::Less)],
    );

    let inner = [
        p3((3, 1), (-1, 1), (1, 2)),
        p3((1, 2), (3, 1), (-1, 1)),
        p3((-1, 1), (1, 2), (3, 1)),
    ];
    check_distance(
        0,
        &inner,
        &[(r(25, 12), Ordering::Equal), (9.into(), Ordering::Less)],
    );
    check_distance(
        -1,
        &inner,
        &[(r(121, 12), Ordering::Equal), (9.into(), Ordering::Greater)],
    );
}

/// The x-axis hull from -10 to 20 contains the origin even when one end
/// repeats. Removing the negative endpoint moves the closest point to 10.
/// A single repeated vertex at 20 has squared distance 400.
#[test]
fn degenerate_triangle_reduces_to_its_closed_segment_hull() {
    let a = p3((-10, 1), (0, 1), (0, 1));
    let b = p3((10, 1), (0, 1), (0, 1));
    let c = p3((20, 1), (0, 1), (0, 1));

    let zero = [
        (Real::zero(), Ordering::Equal),
        (Real::one(), Ordering::Less),
    ];
    let flat = [a.clone(), b.clone(), c.clone()];
    check_distance(0, &flat, &zero);
    check_distance(
        1,
        &flat,
        &[(2.into(), Ordering::Equal), (1.into(), Ordering::Greater)],
    );
    check_distance(0, &[a.clone(), a, c.clone()], &zero);
    check_distance(
        0,
        &[b.clone(), b, c.clone()],
        &[(100.into(), Ordering::Equal)],
    );
    check_distance(
        0,
        &[c.clone(), c.clone(), c],
        &[(400.into(), Ordering::Equal)],
    );
}
