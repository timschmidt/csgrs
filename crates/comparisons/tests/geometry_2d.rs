//! Compare exact planar predicates on small integer inputs with a serialized
//! native oracle. Checked line queries keep failures separate from signed results.
//! Metrics and constructed point coordinates use finite binary64 views.
//! Ignored tests state the expected geometry for known oracle discrepancies.

use std::cmp::Ordering;

use exactcore_hyper_comparison::determinants::{determinant2_projection, incircle2, orientation2};
use exactcore_hyper_comparison::lines::{
    Line2IntersectionProjection, between2, line2_coincident, line2_contains, line2_horizontal,
    line2_intersection_projection, line2_orientation, line2_parallel, line2_reported_dimension,
    line2_vertical, segment2_coincident, segment2_contains, segment2_parallel,
    segment2_reported_dimension,
};
use exactcore_hyper_comparison::metrics::{
    circle2_point_excess_projection, circle2_segment_excess_sign, disk2_gap_projection,
    disk2_line_gap_sign, line2_point_distance_projection, point2_distance_projection,
    segment2_point_distance_projection,
};
use hyperlimit::{
    CircleLineRelation, CircleSegmentRelation, LineSide, Point2, PointSegmentLocation,
    PredicatePolicy, SegmentIntersection, Sign, classify_circle_line2, classify_circle_segment2,
    classify_point_line, classify_point_segment, classify_segment_intersection,
    incircle2 as hyper_incircle2, intersect_supporting_lines2, orient2, orient2d_value,
    point_on_segment,
};
use hyperreal::Real;
use proptest::prelude::*;

/// Require a certified answer for each integer predicate.
const POLICY: PredicatePolicy = PredicatePolicy::STRICT;

/// Embed integer fixture coordinates exactly in the predicate kernel.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(x.into(), y.into())
}

/// Unpack four consecutive XY pairs as endpoints AB and CD.
fn points(coordinates: [i64; 8]) -> [Point2; 4] {
    [
        p(coordinates[0], coordinates[1]),
        p(coordinates[2], coordinates[3]),
        p(coordinates[4], coordinates[5]),
        p(coordinates[6], coordinates[7]),
    ]
}

/// Encode the ordinary orientation or in-circle sign for comparison with CORE.
fn sign_number(sign: Sign) -> i32 {
    match sign {
        Sign::Negative => -1,
        Sign::Zero => 0,
        Sign::Positive => 1,
    }
}

/// Reverse the directed side sign for CORE’s member function only.
fn exactcore_line_side_number(side: LineSide) -> i32 {
    // CORE's Line2d::orientation convention is the reverse of its free
    // orientation2d function and Hyperlimit's directed-line convention.
    match side {
        LineSide::Right => 1,
        LineSide::On => 0,
        LineSide::Left => -1,
    }
}

/// Require finite observations within 2e-12 times the largest magnitude or one.
fn assert_close(left: f64, right: f64, context: &str) {
    let scale = 1.0_f64.max(left.abs()).max(right.abs());
    assert!(
        left.is_finite() && right.is_finite() && (left - right).abs() <= 2.0e-12 * scale,
        "{context}: exactCore={left:.17e}, Hyper={right:.17e}"
    );
}

/// Convert the exact displacement norm to binary64 for the metric comparison.
fn point_distance_hyper(a: &Point2, b: &Point2) -> f64 {
    (a - b).magnitude().unwrap().to_f64_lossy().unwrap()
}

/// Divide the absolute wedge by the length of a nonzero line direction.
fn line_distance_hyper(a: &Point2, b: &Point2, query: &Point2) -> f64 {
    let direction = b - a;
    let offset = query - a;
    let numerator = direction.wedge(&offset).abs();
    (numerator / direction.magnitude().unwrap())
        .unwrap()
        .to_f64_lossy()
        .unwrap()
}

/// Clamp the exact scalar projection to the segment before converting the
/// distance. The small integer inputs make the projection comparisons decidable.
fn segment_distance_hyper(a: &Point2, b: &Point2, query: &Point2) -> f64 {
    let direction = b - a;
    let offset = query - a;
    let projection = direction.dot(&offset);
    let length_squared = direction.norm_squared();
    if projection
        .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
        .ordering()
        .expect("integer projection sign")
        != Ordering::Greater
    {
        return point_distance_hyper(a, query);
    }
    if projection
        .certified_cmp_until(&length_squared, Real::DEFAULT_COMPARISON_FLOOR)
        .ordering()
        .expect("integer projection extent")
        != Ordering::Less
    {
        return point_distance_hyper(b, query);
    }
    line_distance_hyper(a, b, query)
}

#[test]
/// Compare both turn conventions, doubled signed area and incidence, including collinear sites.
fn orientation_area_line_side_and_collinearity_match() {
    let cases = [
        [0, 0, 5, 0, 1, 3],
        [0, 0, 1, 3, 5, 0],
        [-7, 11, 5, -3, 17, -17],
        [1, 1, 3, 3, 9, 9],
    ];
    for coordinates in cases {
        let [a, b, query] = [
            p(coordinates[0], coordinates[1]),
            p(coordinates[2], coordinates[3]),
            p(coordinates[4], coordinates[5]),
        ];
        let hyper_sign = orient2(&a, &b, &query, POLICY).value().unwrap();
        assert_eq!(orientation2(coordinates).unwrap(), sign_number(hyper_sign));
        assert_eq!(
            line2_orientation(coordinates).unwrap(),
            exactcore_line_side_number(
                classify_point_line(&a, &b, &query, POLICY).value().unwrap()
            ),
        );

        let hyper_area = orient2d_value(&a, &b, &query).to_f64_lossy().unwrap();
        assert_close(
            determinant2_projection(coordinates).unwrap(),
            hyper_area,
            "twice signed area",
        );
        assert_eq!(
            line2_contains(coordinates).unwrap(),
            hyper_sign == Sign::Zero,
        );
    }
}

#[test]
/// Distinguish open betweenness from closed membership at both endpoints,
/// beyond the segment and off its supporting line.
fn strict_between_and_closed_segment_point_classification_match() {
    let cases = [
        ([0, 0, 2, 2, 5, 5], PointSegmentLocation::OnSegment),
        ([0, 0, 0, 0, 5, 5], PointSegmentLocation::OnEndpoint),
        ([0, 0, 5, 5, 5, 5], PointSegmentLocation::OnEndpoint),
        ([0, 0, 7, 7, 5, 5], PointSegmentLocation::CollinearOutside),
        ([0, 0, 2, 3, 5, 5], PointSegmentLocation::OffLine),
    ];
    for (coordinates, expected) in cases {
        let a = p(coordinates[0], coordinates[1]);
        let query = p(coordinates[2], coordinates[3]);
        let b = p(coordinates[4], coordinates[5]);
        let hyper = classify_point_segment(&a, &b, &query, POLICY)
            .value()
            .unwrap();
        assert_eq!(hyper, expected);
        assert_eq!(
            between2(coordinates).unwrap(),
            hyper == PointSegmentLocation::OnSegment
        );

        let segment_query = [
            coordinates[0],
            coordinates[1],
            coordinates[4],
            coordinates[5],
            coordinates[2],
            coordinates[3],
        ];
        assert_eq!(
            segment2_contains(segment_query).unwrap(),
            point_on_segment(&a, &b, &query, POLICY).value().unwrap(),
        );
    }
}

#[test]
/// Compare parallelism, coincidence, axis direction and unique intersection
/// coordinates on four pairs of nondegenerate lines.
fn line_relations_and_projected_intersections_match() {
    let cases = [
        [0, 0, 4, 4, 0, 4, 4, 0],
        [0, 0, 4, 0, 0, 3, 4, 3],
        [0, 0, 4, 4, 2, 2, 8, 8],
        [3, -2, 3, 9, -4, 5, 7, 5],
    ];
    for coordinates in cases {
        let [a, b, c, d] = points(coordinates);
        let direction_origin = p(0, 0);
        let first_direction = p(
            coordinates[2] - coordinates[0],
            coordinates[3] - coordinates[1],
        );
        let second_direction = p(
            coordinates[6] - coordinates[4],
            coordinates[7] - coordinates[5],
        );
        let parallel = orient2(
            &direction_origin,
            &first_direction,
            &second_direction,
            POLICY,
        )
        .value()
        .expect("integer directions must certify")
            == Sign::Zero;
        assert_eq!(line2_parallel(coordinates).unwrap(), parallel);

        let coincident = classify_point_line(&a, &b, &c, POLICY)
            .value()
            .expect("integer point incidence must certify")
            == LineSide::On
            && classify_point_line(&a, &b, &d, POLICY)
                .value()
                .expect("integer point incidence must certify")
                == LineSide::On;
        assert_eq!(line2_coincident(coordinates).unwrap(), coincident);

        let core_point = match line2_intersection_projection(coordinates).unwrap() {
            Line2IntersectionProjection::Point(p) => {
                assert!(!parallel);
                Some(p)
            }
            Line2IntersectionProjection::Parallel => {
                assert!(parallel && !coincident);
                None
            }
            Line2IntersectionProjection::Coincident => {
                assert!(coincident);
                None
            }
        };
        let hyperlimit::PredicateOutcome::Decided {
            value: hyper_point,
            certainty: hyperlimit::Certainty::Exact | hyperlimit::Certainty::Filtered,
            ..
        } = intersect_supporting_lines2(&a, &b, &c, &d, POLICY).unwrap()
        else {
            panic!("integer line construction must certify")
        };
        assert_eq!(core_point.is_some(), hyper_point.is_some());
        if let (Some(core), Some(hyper)) = (core_point, hyper_point) {
            assert_close(
                core[0],
                hyper.x.to_f64_lossy().unwrap(),
                "line intersection x",
            );
            assert_close(
                core[1],
                hyper.y.to_f64_lossy().unwrap(),
                "line intersection y",
            );
            assert_eq!(line2_reported_dimension(coordinates).unwrap(), 0);
        }

        assert_eq!(
            line2_vertical(coordinates[..4].try_into().unwrap()).unwrap(),
            coordinates[0] == coordinates[2],
        );
        assert_eq!(
            line2_horizontal(coordinates[..4].try_into().unwrap()).unwrap(),
            coordinates[1] == coordinates[3],
        );
    }
}

#[test]
/// Check dimension, coincidence and parallelism on crossings, touches, overlaps,
/// reversals and disjoint pairs. Reject codes outside the dimension range.
fn segment_intersection_topology_matches() {
    let cases = [
        ([0, 0, 6, 6, 0, 6, 6, 0], SegmentIntersection::Proper),
        ([0, 0, 6, 0, 6, 0, 8, 2], SegmentIntersection::EndpointTouch),
        (
            [0, 0, 6, 0, 2, 0, 8, 0],
            SegmentIntersection::CollinearOverlap,
        ),
        ([0, 0, 6, 0, 6, 0, 0, 0], SegmentIntersection::Identical),
        ([0, 0, 2, 0, 3, 0, 7, 0], SegmentIntersection::Disjoint),
        ([0, 0, 2, 0, 0, 2, 2, 2], SegmentIntersection::Disjoint),
    ];
    for (coordinates, expected) in cases {
        let [a, b, c, d] = points(coordinates);
        let hyper = classify_segment_intersection(&a, &b, &c, &d, POLICY)
            .value()
            .unwrap();
        assert_eq!(hyper, expected);

        let core_dimension = segment2_reported_dimension(coordinates).unwrap();
        assert!((-1..=1).contains(&core_dimension));
        assert_eq!(core_dimension != -1, hyper.intersects());
        // These table entries have nonzero lengths, including the reversal.
        assert_ne!(a, b);
        assert_ne!(c, d);
        assert_eq!(
            core_dimension == 1,
            hyper.is_collinear_overlap_or_identical()
        );
        assert_eq!(
            segment2_coincident(coordinates).unwrap(),
            hyper == SegmentIntersection::Identical
        );

        let parallel = orient2(
            &p(0, 0),
            &p(
                coordinates[2] - coordinates[0],
                coordinates[3] - coordinates[1],
            ),
            &p(
                coordinates[6] - coordinates[4],
                coordinates[7] - coordinates[5],
            ),
            POLICY,
        )
        .value()
        .expect("integer directions must certify")
            == Sign::Zero;
        assert_eq!(segment2_parallel(coordinates).unwrap(), parallel);
    }
}

#[test]
/// Exercise the winding-dependent in-circle convention including a cocircular query.
fn incircle_sign_matches_for_both_windings_and_boundary() {
    let cases = [
        [0, 0, 4, 0, 0, 4, 1, 1],
        [0, 0, 0, 4, 4, 0, 1, 1],
        [0, 0, 4, 0, 0, 4, 4, 4],
        [0, 0, 4, 0, 0, 4, 5, 5],
    ];
    for coordinates in cases {
        let [a, b, c, query] = points(coordinates);
        let hyper = hyper_incircle2(&a, &b, &c, &query, POLICY).value().unwrap();
        assert_eq!(incircle2(coordinates).unwrap(), sign_number(hyper));
    }
}

#[test]
/// Compare point and support distances at both projection extremes and in the interior.
fn point_line_and_segment_distances_match() {
    let point_cases = [[0, 0, 3, 4], [-7, 11, 5, 16], [4, -2, 4, -2]];
    for coordinates in point_cases {
        let a = p(coordinates[0], coordinates[1]);
        let b = p(coordinates[2], coordinates[3]);
        assert_close(
            point2_distance_projection(coordinates).unwrap(),
            point_distance_hyper(&a, &b),
            "point distance",
        );
    }

    let cases = [
        [0, 0, 0, 7, 3, 4],
        [0, 0, 6, 8, 3, 4],
        [-2, 1, 4, 1, 1, 5],
        [0, 0, 4, 0, 0, 4],
        [0, 0, 4, 0, 4, 4],
        [0, 0, 4, 0, -3, 4],
        [0, 0, 4, 0, 7, 4],
    ];
    for coordinates in cases {
        let a = p(coordinates[0], coordinates[1]);
        let b = p(coordinates[2], coordinates[3]);
        let query = p(coordinates[4], coordinates[5]);
        assert_close(
            line2_point_distance_projection(coordinates).unwrap(),
            line_distance_hyper(&a, &b, &query),
            "line-point distance",
        );
        assert_close(
            segment2_point_distance_projection(coordinates).unwrap(),
            segment_distance_hyper(&a, &b, &query),
            "segment-point distance",
        );
    }
}

#[test]
/// Check the coarse native circle metrics against finer boundary classifications.
/// A clamped line distance cannot distinguish a secant from a tangent.
fn circle_line_and_segment_boundary_relations_match() {
    let center = p(0, 0);
    let radius_squared: Real = 25.into();
    let line_cases = [
        ([0, 0, -10, 0, 10, 0], CircleLineRelation::Secant),
        ([0, 0, -10, 5, 10, 5], CircleLineRelation::Tangent),
        ([0, 0, -10, 6, 10, 6], CircleLineRelation::Disjoint),
    ];
    for (coordinates, expected) in line_cases {
        let a = p(coordinates[2], coordinates[3]);
        let b = p(coordinates[4], coordinates[5]);
        let hyper = classify_circle_line2(&center, &radius_squared, &a, &b, POLICY)
            .unwrap()
            .value()
            .unwrap();
        assert_eq!(hyper, expected);
        let core_sign = disk2_line_gap_sign(5, coordinates).unwrap();
        let hyper_sign = match hyper {
            // CORE's Circle2d::distance(Line2d) clamps negative distances to
            // zero, so secants and tangencies intentionally collapse here.
            CircleLineRelation::Secant | CircleLineRelation::Tangent => 0,
            CircleLineRelation::Disjoint => 1,
            CircleLineRelation::DegenerateLine => unreachable!(),
        };
        assert_eq!(core_sign, hyper_sign);
    }

    let segment_cases = [
        (
            [0, 0, -10, 0, 10, 0],
            CircleSegmentRelation::TwoCrossings,
            -1,
        ),
        (
            [0, 0, -1, 0, 1, 0],
            CircleSegmentRelation::ContainedInside,
            -1,
        ),
        // The vertical segment is tangent at (5,0). The radial one
        // leaves the disk immediately. The third passes through it.
        // Endpoint positions alone cannot distinguish these cases.
        (
            [0, 0, 5, 0, 8, 0],
            CircleSegmentRelation::BoundaryToOutside,
            0,
        ),
        (
            [0, 0, 5, 0, -8, 0],
            CircleSegmentRelation::BoundaryToOutside,
            -1,
        ),
        (
            [0, 0, 5, 0, 5, 3],
            CircleSegmentRelation::BoundaryToOutside,
            0,
        ),
        (
            [0, 0, -10, 5, 10, 5],
            CircleSegmentRelation::InteriorTouch,
            0,
        ),
        ([0, 0, 6, 0, 9, 0], CircleSegmentRelation::Disjoint, 1),
    ];
    for (coordinates, expected, expected_core_sign) in segment_cases {
        let a = p(coordinates[2], coordinates[3]);
        let b = p(coordinates[4], coordinates[5]);
        let hyper = classify_circle_segment2(&center, &radius_squared, &a, &b, POLICY)
            .unwrap()
            .value()
            .unwrap();
        assert_eq!(hyper, expected);
        assert_eq!(
            circle2_segment_excess_sign(5, coordinates).unwrap(),
            expected_core_sign
        );
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    #[test]
    /// Compare orientation on arbitrary triples with coordinates in the inclusive range −10000 to 10000.
    fn integer_orientation_properties_match(coordinates in prop::array::uniform6(-10_000_i64..=10_000)) {
        let a = p(coordinates[0], coordinates[1]);
        let b = p(coordinates[2], coordinates[3]);
        let c = p(coordinates[4], coordinates[5]);
        let hyper = orient2(&a, &b, &c, POLICY).value().unwrap();
        prop_assert_eq!(orientation2(coordinates).unwrap(), sign_number(hyper));
    }

    #[test]
    /// Exclude collapsed segments and check dimension and positive overlap on integer pairs.
    fn nondegenerate_segment_intersection_properties_match(coordinates in prop::array::uniform8(-100_i64..=100)) {
        prop_assume!(coordinates[0] != coordinates[2] || coordinates[1] != coordinates[3]);
        prop_assume!(coordinates[4] != coordinates[6] || coordinates[5] != coordinates[7]);
        let [a, b, c, d] = points(coordinates);
        let hyper = classify_segment_intersection(&a, &b, &c, &d, POLICY).value().unwrap();
        let core = segment2_reported_dimension(coordinates).unwrap();
        prop_assert!((-1..=1).contains(&core));
        prop_assert_eq!(core != -1, hyper.intersects());
        prop_assert_eq!(core == 1, hyper.is_collinear_overlap_or_identical());
    }
}

#[test]
#[ignore = "known exactCorelib Line2d::intersects checks parallel before coincident"]
/// Require dimension one for a shared supporting line despite the parallel-first oracle test.
fn exactcore_coincident_lines_report_disjoint_dimension() {
    let coordinates = [0, 0, 4, 4, 2, 2, 8, 8];
    assert_eq!(line2_reported_dimension(coordinates).unwrap(), 1);
}

#[test]
#[ignore = "known exactCorelib Line2d orientation convention is reversed"]
/// Record the sign disagreement between the directed line and free orientation tests.
fn exactcore_line_member_orientation_does_not_match_free_orientation2d() {
    let coordinates = [0, 0, 5, 0, 1, 3];

    assert_eq!(
        line2_orientation(coordinates).unwrap(),
        orientation2(coordinates).unwrap()
    );
}

#[test]
#[ignore = "known exactCorelib Circle2d line distance clamps secants to zero"]
/// Require negative distance excess for a diameter line, which the oracle clamps to zero.
fn exactcore_circle_line_distance_is_not_a_signed_boundary_distance() {
    assert_eq!(disk2_line_gap_sign(5, [0, 0, -10, 0, 10, 0]).unwrap(), -1);
}

/// Reproduce CORE report C3. Nested, intersecting and externally tangent
/// disks have zero gap, even when their boundaries are disjoint. The
/// point overload retains the signed excess inside the same radius.
#[test]
fn disk_gap_and_signed_point_excess_are_distinct() {
    assert_eq!(circle2_point_excess_projection(5, [0, 0, 0, 0]), Ok(-5.0));
    for (x, expected) in [(1, 0.0), (4, 0.0), (7, 0.0), (10, 3.0)] {
        assert_eq!(disk2_gap_projection(5, 2, [0, 0, x, 0]), Ok(expected));
        assert_eq!(disk2_gap_projection(2, 5, [x, 0, 0, 0]), Ok(expected));
    }
}

/// The strict middle point distinguishes correct argument order from testing
/// the final point against the first two. Retired IDs must not select new data.
#[test]
fn strict_between_benchmark_uses_the_middle_point() {
    use exactcore_hyper_comparison::PreparedBenchmark;
    assert!(between2([0, 0, 6, 1, 12, 2]).unwrap());
    assert!(!between2([0, 0, 12, 2, 6, 1]).unwrap());
    PreparedBenchmark::new("geometry2.strict_between")
        .unwrap()
        .run_iterations(2)
        .unwrap();
    assert!(PreparedBenchmark::new("geometry2.between").is_err());
}

/// The exact radius is one larger than its nearest binary64 projection.
/// Only the final distance may be converted, even when both radii are large.
#[test]
fn circle_distance_preserves_integer_radii_before_subtraction() {
    let n = 1_i64 << 53;
    let radius = n + 1;
    assert_eq!(
        [
            circle2_point_excess_projection(radius, [0, 0, n, 0]).unwrap(),
            circle2_point_excess_projection(radius, [0, 0, radius, 0]).unwrap(),
            disk2_gap_projection(radius, 5, [0, 0, radius + 6, 0]).unwrap(),
            disk2_gap_projection(5, radius, [0, 0, radius + 6, 0]).unwrap(),
            disk2_gap_projection(radius, radius, [0, 0, 2 * radius, 0]).unwrap(),
        ],
        [-1.0, 0.0, 1.0, 1.0, 0.0]
    );
}

/// The intersection object retains its full dimension even though the
/// separate parallel-first dimension predicate gives the disjoint code.
#[test]
fn coincident_lines_return_a_line_despite_the_dimension_report() {
    let same = [0, 0, 4, 4, 2, 2, 8, 8];
    assert_eq!(line2_reported_dimension(same), Ok(-1));
    assert_eq!(line2_coincident(same), Ok(true));
    assert_eq!(
        line2_intersection_projection(same),
        Ok(Line2IntersectionProjection::Coincident)
    );
    let parallel = [0, 0, 4, 4, 2, 3, 8, 9];
    assert_eq!(line2_reported_dimension(parallel), Ok(-1));
    assert_eq!(line2_coincident(parallel), Ok(false));
    assert_eq!(
        line2_intersection_projection(parallel),
        Ok(Line2IntersectionProjection::Parallel)
    );
}

/// A singleton strictly inside a longer closed segment contributes one
/// common point in either operand order. CORE reports dimension one.
#[test]
fn singleton_segment_contact_has_zero_dimension() {
    for coords in [[1, 0, 1, 0, 0, 0, 3, 0], [0, 0, 3, 0, 1, 0, 1, 0]] {
        let [a, b, c, d] = points(coords);
        assert_eq!(
            classify_segment_intersection(&a, &b, &c, &d, POLICY).value(),
            Some(SegmentIntersection::EndpointTouch)
        );
        assert_eq!(segment2_reported_dimension(coords), Ok(1));
        assert_eq!(segment2_coincident(coords), Ok(false));
    }
    let both = [1, 0, 1, 0, 1, 0, 1, 0];
    assert_eq!(segment2_coincident(both), Ok(true));
    assert_eq!(segment2_reported_dimension(both), Ok(1));
    assert_eq!(segment2_contains([1, 0, 1, 0, 1, 0]), Ok(true));
    assert_eq!(segment2_contains([1, 0, 1, 0, 2, 0]), Ok(false));
    assert_eq!(between2([1, 0, 1, 0, 1, 0]), Ok(false));
}

/// Neighboring exact vertical lines remain distinct even when the
/// projected intersection with y = 1 loses a unit in x.
#[test]
fn line_projection_does_not_determine_incidence() {
    let x = (1_i64 << 53) + 1;
    assert_eq!(line2_contains([x, 0, x, 2, x - 1, 1]), Ok(false));
    assert_eq!(line2_contains([x, 0, x, 2, x, 1]), Ok(true));
    assert_eq!(
        line2_intersection_projection([x, 0, x, 2, x - 1, 1, x + 1, 1]),
        Ok(Line2IntersectionProjection::Point([(x - 1) as f64, 1.]))
    );
    assert_eq!(
        line2_intersection_projection([x, 0, x, 2, x - 1, 0, x - 1, 2]),
        Ok(Line2IntersectionProjection::Parallel)
    );
    let lo = i64::MIN;
    let hi = i64::MAX;
    assert_eq!(
        line2_intersection_projection([lo, 0, hi, 0, 0, lo, 0, hi]),
        Ok(Line2IntersectionProjection::Point([0., 0.]))
    );
    assert_eq!(between2([lo, 0, 0, 0, hi, 0]), Ok(true));
}

/// The lines y = n x and x + n y = 1 meet at x = 1/(1+n²).
/// Reflect both across the y axis to test the opposite nonzero sign.
/// At n = 2⁶³−1 the projected magnitude rounds to 2⁻¹²⁶.
#[test]
fn small_rational_intersections_survive_zero_resolution() {
    let n = i64::MAX;
    for sign in [-1, 1] {
        let input = [0, 0, sign, n, sign, 0, sign * (1 - n), 1];
        assert_eq!(
            line2_intersection_projection(input),
            Ok(Line2IntersectionProjection::Point([
                sign as f64 * 2_f64.powi(-126),
                2_f64.powi(-63)
            ]))
        );
    }
}

/// All four native calls used to terminate the process on a zero line
/// denominator. A singleton segment has distance five to the origin,
/// while a repeated point defines no unique supporting line.
#[test]
fn planar_metric_collapse_preserves_singletons_and_rejects_lines() {
    use exactcore_hyper_comparison::OracleError;
    let repeated = [3, 4, 3, 4, 0, 0];
    let centered = [0, 0, 3, 4, 3, 4];
    assert_eq!(
        line2_point_distance_projection(repeated),
        Err(OracleError {
            operation: "line2_point_distance_projection",
            status: -3
        })
    );
    assert_eq!(
        disk2_line_gap_sign(5, centered),
        Err(OracleError {
            operation: "disk2_line_gap_sign",
            status: -3
        })
    );
    assert_eq!(segment2_point_distance_projection(repeated), Ok(5.0));
    assert_eq!(segment_distance_hyper(&p(3, 4), &p(3, 4), &p(0, 0)), 5.0);
    for (radius, sign) in [(0, 1), (4, 1), (5, 0), (6, -1)] {
        assert_eq!(circle2_segment_excess_sign(radius, centered), Ok(sign));
    }
    assert_eq!(circle2_segment_excess_sign(0, [0; 6]), Ok(0));
    assert_eq!(segment2_point_distance_projection([0; 6]), Ok(0.0));
}

/// Distinguish invalid radii from the geometric negative sign and
/// exercise the singleton disk on both sides of the contact threshold.
#[test]
fn planar_metric_domains_keep_negative_excess_separate_from_errors() {
    let xy = [0, 0, 3, 4];
    let span = [0, 0, 3, 4, 3, -4];
    for radius in [-1, i64::MIN] {
        assert_eq!(
            circle2_point_excess_projection(radius, xy)
                .unwrap_err()
                .status,
            -3
        );
        assert_eq!(disk2_gap_projection(radius, 0, xy).unwrap_err().status, -3);
        assert_eq!(disk2_gap_projection(0, radius, xy).unwrap_err().status, -3);
        assert_eq!(
            circle2_segment_excess_sign(radius, span)
                .unwrap_err()
                .status,
            -3
        );
        assert_eq!(disk2_line_gap_sign(radius, span).unwrap_err().status, -3);
    }
    assert_eq!(circle2_segment_excess_sign(4, span), Ok(-1));
    assert_eq!(circle2_point_excess_projection(6, xy), Ok(-1.0));
    assert_eq!(disk2_gap_projection(0, 0, xy), Ok(5.0));
    assert_eq!(disk2_gap_projection(0, 6, xy), Ok(0.0));
    assert_eq!(disk2_line_gap_sign(0, span), Ok(1));
    assert_eq!(disk2_line_gap_sign(0, [0, 0, -1, 0, 1, 0]), Ok(0));
}

/// For M = i64::MAX, sqrt(M² + 1) − M is positive and smaller
/// than 1/(2M). Rounding the norm first loses that gap completely.
/// The long support has determinant one against the query offset.
#[test]
fn planar_metric_projection_follows_exact_cancellation() {
    let m = i64::MAX;
    let right = [0, 0, m, 1];
    let excess = circle2_point_excess_projection(m, right).unwrap();
    assert!(excess > 0.0);
    assert_eq!(excess, 2.0_f64.powi(-64));
    assert_eq!(disk2_gap_projection(m - 1, 1, right), Ok(excess));
    assert_eq!(disk2_gap_projection(1, m - 1, right), Ok(excess));
    assert_eq!(disk2_gap_projection(m - 1, 1, [0, 0, m, 0]), Ok(0.0));
    let long = [-m, -m, m, m - 1, -m + 1, -m + 1];
    let d = line2_point_distance_projection(long).unwrap();
    assert!(d > 2.0_f64.powi(-65) && d < 2.0_f64.powi(-64));
    assert_eq!(segment2_point_distance_projection(long), Ok(d));
}

/// Consecutive odd integers above 2^53 are exact half-way cases.
/// Their nearest even significands lie on opposite sides of the ties.
#[test]
fn planar_projection_rounds_integer_ties_in_both_directions() {
    let n = 1_i64 << 53;
    for (x, rounded) in [(n + 1, n), (n + 3, n + 4)] {
        let xy = [0, 0, x, 0];
        assert_eq!(point2_distance_projection(xy), Ok(rounded as f64));
        assert_eq!(circle2_point_excess_projection(0, xy), Ok(rounded as f64));
        assert_eq!(disk2_gap_projection(0, 0, xy), Ok(rounded as f64));
        assert_eq!(
            line2_point_distance_projection([0, 0, 0, 1, x, 0]),
            Ok(rounded as f64)
        );
        assert_eq!(
            segment2_point_distance_projection([0, 0, 0, 1, x, 0]),
            Ok(rounded as f64)
        );
    }
}

/// The native constructor exits on zero orientation. Preserve both the
/// collinear and repeated-point failures and verify the next query works.
#[test]
fn degenerate_circle_refuses_construction_without_exiting() {
    for flat in [
        [0, 0, 1, 1, 2, 2, 0, 1],
        [0, 0, 1, 1, 0, 0, 0, 1],
        [1, 1, 1, 1, 1, 1, 1, 1],
    ] {
        let abc = flat[..6].try_into().unwrap();
        assert_eq!(orientation2(abc), Ok(0));
        assert_eq!(determinant2_projection(abc), Ok(0.));
        assert_eq!(
            incircle2(flat),
            Err(exactcore_hyper_comparison::OracleError {
                operation: "incircle2",
                status: -3
            })
        );
        assert_eq!(incircle2([0, 0, 4, 0, 0, 4, 1, 1]), Ok(1));
    }
}

/// The two products in the wedge differ by one. Rounding the inputs
/// would collapse the turn and the translated circle's defining triangle.
#[test]
fn large_planar_coordinates_are_lifted_before_subtraction() {
    let m = i64::MAX;
    let triangle = [0, 0, m, m - 1, m - 1, m - 2];
    assert_eq!(orientation2(triangle), Ok(-1));
    assert_eq!(determinant2_projection(triangle), Ok(-1.));
    let x = m - 2;
    for (q, expected) in [(m - 1, 1), (m, 0), (m - 3, -1)] {
        assert_eq!(incircle2([x, x, m, x, x, m, q, q]), Ok(expected));
        assert_eq!(incircle2([x, x, x, m, m, x, q, q]), Ok(-expected));
    }
}
