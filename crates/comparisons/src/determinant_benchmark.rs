//! Checked determinant workloads shared by the Hyper timing and memory
//! runs. Each closure lifts its input once. A wrong answer, unavailable
//! projection or uncertified predicate panics inside the measured loop.
//! These small integer projections are exactly representable.

use crate::{
    certified,
    planar_benchmark::point,
    vector_benchmark::{LEFT2, RIGHT2},
};
use hyperlattice::{Matrix3, Point3, Real, Vector2};
use hyperlimit::{PredicatePolicy, Sign, incircle2, orient2, orient2d_value, orient3};

/// A counterclockwise triangle with signed determinant 215.
pub const TRIANGLE: [i64; 6] = [0, 0, 13, 2, 3, 17];
/// Query strictly inside the circumcircle of [`TRIANGLE`].
pub const CIRCLE_QUERY: [i64; 8] = {
    let [ax, ay, bx, by, cx, cy] = TRIANGLE;
    [ax, ay, bx, by, cx, cy, 4, 4]
};
/// Four XYZ triples with signed determinant −4146 relative to D.
pub const TETRAHEDRON: [i64; 12] = [0, 0, 0, 13, 2, 1, 3, 17, -2, 4, 5, 19];

/// Project the wedge directly from the planar vector pair.
pub fn wedge() -> impl Fn() -> f64 {
    let left = Vector2::new(LEFT2.map(Real::from));
    let right = Vector2::new(RIGHT2.map(Real::from));
    move || project(left.wedge(&right), 61.)
}

/// Preserve the original XY order for all three planar queries.
fn triangle() -> [hyperlattice::Point2; 3] {
    let [ax, ay, bx, by, cx, cy] = TRIANGLE;
    [point(ax, ay), point(bx, by), point(cx, cy)]
}

/// Require a certified positive turn on [`TRIANGLE`].
pub fn turn(policy: PredicatePolicy) -> impl Fn() -> Sign {
    let [a, b, c] = triangle();
    move || {
        let sign = certified(orient2(&a, &b, &c, policy));
        assert_eq!(sign, Sign::Positive);
        sign
    }
}

/// Project twice the signed area of [`TRIANGLE`].
pub fn area() -> impl Fn() -> f64 {
    let [a, b, c] = triangle();
    move || project(orient2d_value(&a, &b, &c), 215.)
}

/// Check certified interior incidence with the original winding.
pub fn incircle(policy: PredicatePolicy) -> impl Fn() -> Sign {
    let [a, b, c] = triangle();
    let d = point(CIRCLE_QUERY[6], CIRCLE_QUERY[7]);
    move || {
        let sign = certified(incircle2(&a, &b, &c, &d, policy));
        assert_eq!(sign, Sign::Positive);
        sign
    }
}

/// Lift the four triples in their stored order without binary64 conversion.
fn tetrahedron() -> [Point3; 4] {
    std::array::from_fn(|i| {
        let j = 3 * i;
        Point3::new(
            TETRAHEDRON[j].into(),
            TETRAHEDRON[j + 1].into(),
            TETRAHEDRON[j + 2].into(),
        )
    })
}

/// Require a certified negative orientation for [`TETRAHEDRON`].
pub fn orientation(policy: PredicatePolicy) -> impl Fn() -> Sign {
    let [a, b, c, d] = tetrahedron();
    move || {
        let sign = certified(orient3(&a, &b, &c, &d, policy));
        assert_eq!(sign, Sign::Negative);
        sign
    }
}

/// Build rows A−D, B−D and C−D and project six times the signed volume.
pub fn volume() -> impl Fn() -> f64 {
    let [a, b, c, d] = tetrahedron();
    move || {
        let rows = [&a, &b, &c].map(|p| [&p.x - &d.x, &p.y - &d.y, &p.z - &d.z]);
        project(Matrix3::new(rows).determinant(), -4146.)
    }
}

/// Require the binary64 observation to equal the small integer target.
fn project(value: Real, expected: f64) -> f64 {
    let result = value.to_f64_lossy().expect("finite determinant");
    assert_eq!(result, expected);
    result
}

#[cfg(test)]
mod tests {
    //! Keep both policy paths and repeated use in the acceptance suite.
    use super::*;

    /// The small fixed inputs require certified signs even when the
    /// policy permits an approximate terminal. Reuse each retained input.
    #[test]
    fn checked_results_survive_repeated_evaluation() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let (turn, incircle, orientation) =
                (turn(policy), incircle(policy), orientation(policy));
            let (wedge, area, volume) = (wedge(), area(), volume());
            for _ in 0..2 {
                assert_eq!(turn(), Sign::Positive);
                assert_eq!(incircle(), Sign::Positive);
                assert_eq!(orientation(), Sign::Negative);
                assert_eq!((wedge(), area(), volume()), (61., 215., -4146.));
            }
        }
    }
}
