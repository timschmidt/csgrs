//! Fixed planar inputs shared by the timing and allocation runners. Each
//! closure checks its exact answer and panics on a refusal or mismatch.
//! Only the one-shot oracle projects metric results to binary64.
//! The native Delaunay fixture returns its checked index triples directly.

use crate::certified;
use hyperlimit::{
    CircleLineRelation, CircleSegmentRelation, Point2, PredicateOutcome, PredicatePolicy, Sign,
    classify_circle_line2, classify_circle_segment2, classify_real_sign,
    intersect_supporting_lines2,
};
use hyperreal::{Real, RealSign};
use hypertri::{
    DelaunayComplex, PointD, TriangulationCertainty, TriangulationContext, TriangulationOutcome,
};

/// Embed integer coordinates directly as exact planar scalars.
pub(crate) fn point(x: i64, y: i64) -> Point2 {
    Point2::new(x.into(), y.into())
}

/// The lines meet at the first segment's endpoint, five eighths of the
/// way from (3,17) to (19,−7). No other point belongs to both supports.
pub fn intersection() -> impl Fn() -> Point2 {
    let a = point(0, 0);
    let b = point(13, 2);
    let c = point(3, 17);
    let d = point(19, -7);
    move || {
        let hit = certified(
            intersect_supporting_lines2(&a, &b, &c, &d, PredicatePolicy::STRICT).unwrap(),
        )
        .expect("fixture has a unique intersection");
        assert_eq!(hit, b);
        hit
    }
}

/// The line y = 7 misses the radius-five circle, even without clipping.
pub fn circle_line(policy: PredicatePolicy) -> impl Fn() -> CircleLineRelation {
    let (center, squared) = (point(0, 0), Real::from(25));
    let (a, b) = (point(-10, 7), point(10, 7));
    move || {
        let result = certified(
            classify_circle_line2(&center, &squared, &a, &b, policy)
                .expect("nonnegative squared radius"),
        );
        assert_eq!(result, CircleLineRelation::Disjoint);
        result
    }
}

/// The closed segment on y = 7 stays strictly outside the disk.
pub fn circle_segment(policy: PredicatePolicy) -> impl Fn() -> CircleSegmentRelation {
    let (center, squared) = (point(0, 0), Real::from(25));
    let (a, b) = (point(-10, 7), point(10, 7));
    move || {
        let result = certified(
            classify_circle_segment2(&center, &squared, &a, &b, policy)
                .expect("nonnegative squared radius"),
        );
        assert_eq!(result, CircleSegmentRelation::Disjoint);
        result
    }
}

/// Restore the positive length and verify its defining square by radical reduction.
/// The fixed disk pair is separated, so clamping must leave its gap intact.
pub(crate) fn check_length(value: &Real, offset: i32, squared: impl Into<Real>) {
    let length = value + Real::from(offset);
    assert_eq!(
        length.radical_tower_sign(),
        Some(RealSign::Positive),
        "expected positive center distance"
    );
    let residual = &length * &length - squared.into();
    assert_eq!(residual.radical_tower_sign(), Some(RealSign::Zero));
}

/// Signed point distance from the origin-centered radius-five circle.
/// The squared distance to the center is 13² + 7² = 218.
pub fn circle_point_distance() -> impl Fn() -> Real {
    let (center, query, radius) = (point(0, 0), point(13, 7), Real::from(5));
    move || {
        let value = (&query - &center).magnitude().unwrap() - radius.clone();
        check_length(&value, 5, 218);
        value
    }
}

/// Clamp only after a certified sign. In particular an unresolved comparison
/// cannot stand in for intersecting disks.
fn exterior_gap(value: Real, sign: PredicateOutcome<Sign>) -> Real {
    match certified(sign) {
        Sign::Positive => value,
        Sign::Negative | Sign::Zero => Real::zero(),
    }
}

/// Clamped separation for two disks with radii 5 and 7. The squared
/// center distance 305 exceeds the squared radius sum 144.
pub fn circle_gap(policy: PredicatePolicy) -> impl Fn() -> Real {
    let (a, b, radii) = (point(0, 0), point(17, 4), Real::from(12));
    move || {
        let separation = (&b - &a).magnitude().unwrap() - radii.clone();
        let sign = classify_real_sign(&separation, policy);
        let value = exterior_gap(separation, sign);
        check_length(&value, 12, 305);
        value
    }
}

/// Exact hypotenuse of the 3–4–5 triangle.
pub fn point_distance() -> impl Fn() -> Real {
    let (a, b) = (point(0, 0), point(3, 4));
    move || {
        let distance = (&a - &b).magnitude().unwrap();
        assert_eq!(distance, Real::from(5));
        distance
    }
}

/// Check only the finite binary64 projection returned by the one-shot
/// adapter. The allowance matches the differential tests for these small
/// irrational distances. Retained native and Rust runs check exact squares.
pub fn projected_metric(mut read: impl FnMut() -> f64, expected: f64) -> impl FnMut() -> f64 {
    move || {
        let value = read();
        let scale = 1.0_f64.max(value.abs()).max(expected.abs());
        assert!(
            value.is_finite()
                && expected.is_finite()
                && (value - expected).abs() <= 2.0e-12 * scale,
            "invalid distance projection: {value} vs {expected}"
        );
        value
    }
}

/// The first five sites form a convex pentagon around site 5.
const SITES: [[i64; 2]; 6] = [[0, 0], [6, 0], [7, 4], [3, 7], [-2, 4], [2, 3]];

/// Empty-circle triples in the lexicographic order of both exhaustive builders.
/// Each hull edge gives one cell with site 5. All other sites lie strictly outside
/// its circle. These indices describe this fixture only.
const FAN: [[u32; 3]; 5] = [[0, 1, 5], [0, 4, 5], [1, 2, 5], [2, 3, 5], [3, 4, 5]];

/// Run the one-shot native oracle. Abort the measurement on failure or if
/// any original index differs from the expected six-site fan.
pub fn native_delaunay() -> Vec<[u32; 3]> {
    let cells = crate::empty_circle_triples(&SITES).unwrap();
    assert_eq!(cells, FAN, "unexpected native Delaunay cells");
    cells
}

/// Keep all six inputs outside the measured loop. Each invocation constructs
/// the exhaustive complex under the chosen policy and returns its receipt.
/// Panic on refusal, approximate decisions or a different site or cell table.
pub fn delaunay(policy: PredicatePolicy) -> impl Fn() -> TriangulationOutcome<DelaunayComplex> {
    let context = TriangulationContext::new(policy);
    let points = SITES.map(|[x, y]| PointD::new(vec![x.into(), y.into()]));
    move || {
        let result = hypertri::nd::delaunay_complex(&context, &points).unwrap();
        check_fan(&points, &result);
        result
    }
}

/// Verify the retained sites and complete index list without a second geometric construction.
fn check_fan(points: &[PointD], result: &TriangulationOutcome<DelaunayComplex>) {
    assert_eq!(
        result.certainty,
        TriangulationCertainty::Certified,
        "uncertified Delaunay complex"
    );
    let complex = &result.value;
    assert_eq!(complex.dimension(), 2);
    assert_eq!(complex.points(), points);
    assert_eq!(complex.cells().len(), FAN.len(), "incomplete Delaunay fan");
    for (cell, expected) in complex.cells().iter().zip(FAN) {
        assert_eq!(
            cell.indices(),
            expected.map(|i| i as usize),
            "unexpected Delaunay cell"
        );
    }
}

#[cfg(test)]
/// Check fan completeness, the distance clamp and the refusal boundaries independently.
mod tests {
    use super::*;
    use hyperlimit::{Escalation, RefinementNeed};

    /// Exercise both policy selections and reuse each captured site table.
    #[test]
    fn certified_fan_repeats() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let run = delaunay(policy);
            assert_eq!(run(), run());
        }
    }

    /// Correct indices alone cannot certify approximate predicate decisions.
    #[test]
    #[should_panic(expected = "uncertified Delaunay complex")]
    fn approximate_fan_is_not_a_completed_sample() {
        let mut result = delaunay(PredicatePolicy::STRICT)();
        result.certainty = TriangulationCertainty::Approximate512Consumed;
        check_fan(result.value.points(), &result);
    }

    /// A list of valid empty circles may still be missing the last hull edge.
    #[test]
    #[should_panic(expected = "incomplete Delaunay fan")]
    fn incomplete_fan_is_not_a_completed_sample() {
        let mut result = delaunay(PredicatePolicy::STRICT)();
        let points = result.value.points().to_vec();
        let cells = result.value.cells()[..4].to_vec();
        result.value = DelaunayComplex::from_parts(2, points.clone(), cells);
        check_fan(&points, &result);
    }

    /// A repeated face cannot stand in for a missing one even at the correct count.
    #[test]
    #[should_panic(expected = "unexpected Delaunay cell")]
    fn repeated_cell_is_not_a_completed_sample() {
        let mut result = delaunay(PredicatePolicy::STRICT)();
        let points = result.value.points().to_vec();
        let mut cells = result.value.cells().to_vec();
        cells[4] = cells[0].clone();
        result.value = DelaunayComplex::from_parts(2, points.clone(), cells);
        check_fan(&points, &result);
    }

    /// Exercise all three certified signs, including overlapping disks.
    #[test]
    fn gap_clamps_only_nonpositive_values() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for (excess, expected) in [(-2, 0), (0, 0), (2, 2)] {
                let value = Real::from(excess);
                let sign = classify_real_sign(&value, policy);
                assert_eq!(exterior_gap(value, sign), Real::from(expected));
            }
            circle_gap(policy)();
            circle_line(policy)();
            circle_segment(policy)();
        }
    }

    /// A missing sign must stop the benchmark before a distance is published.
    #[test]
    #[should_panic(expected = "uncertified benchmark: Unknown")]
    fn undecided_gap_is_not_contact() {
        exterior_gap(
            Real::one(),
            PredicateOutcome::Unknown {
                needed: RefinementNeed::Unsupported,
                stage: Escalation::Undecided,
            },
        );
    }

    /// A terminal zero cannot certify a vanishing gap.
    #[test]
    #[should_panic(expected = "uncertified benchmark: Decided")]
    fn terminal_gap_is_not_contact() {
        exterior_gap(
            Real::one(),
            PredicateOutcome::Decided {
                value: Sign::Zero,
                certainty: hyperlimit::Certainty::Approximate,
                stage: Escalation::Refined,
            },
        );
    }

    /// The squared value alone also accepts the negative root.
    #[test]
    #[should_panic(expected = "positive center distance")]
    fn reject_negative_root() {
        check_length(&Real::from(-10), 5, 25);
    }

    /// Reject a nonfinite distance even when the test callback returns it directly.
    #[test]
    #[should_panic(expected = "invalid distance projection")]
    fn reject_missing_metric() {
        projected_metric(|| f64::NAN, 5.0)();
    }
}
