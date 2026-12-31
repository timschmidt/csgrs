//! Compare exact integer path fixtures with CORE predicates and metric observations.
//! Segment-to-center distance minus radius measures disk penetration. Boundary
//! contacts also depend on the finite segment endpoints and selected arc sweep.

use exactcore_hyper_comparison::lines::{
    between2, line2_horizontal, line2_vertical, segment2_coincident,
};
use exactcore_hyper_comparison::metrics::{
    circle2_point_excess_projection, circle2_segment_excess_sign, disk2_gap_projection,
    point2_distance_projection,
};
use exactcore_hyper_comparison::real;
use hyperlimit::{Certainty, Escalation, Point2, PredicateOutcome, PredicatePolicy};
use hyperpath::{
    ArcDirection, CardinalPoint, CircularArc, ExplicitArcPointClassification,
    ExplicitCircleRelationClass, ExplicitCircularArc, LineExplicitArcIntersectionClass,
    LinePathSegment, SegmentParameterOrder,
};
use hyperreal::Real;

/// Require a certified decision for each Hyperpath fixture.
const POLICY: PredicatePolicy = PredicatePolicy::STRICT;

/// Embed an integer fixture coordinate as an exact scalar.
fn r(value: i64) -> Real {
    value.into()
}

/// Construct an exact planar point from two integer coordinates.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Build a directed segment from the integer endpoint fixtures.
fn line(x0: i64, y0: i64, x1: i64, y1: i64) -> LinePathSegment {
    LinePathSegment::new(p(x0, y0), p(x1, y1), POLICY).unwrap()
}

/// Build a counterclockwise full turn with its seam at the east pole.
fn full_circle(center_x: i64, radius: i64) -> ExplicitCircularArc {
    ExplicitCircularArc::new(
        p(center_x, 0),
        r(radius),
        p(center_x + radius, 0),
        p(center_x + radius, 0),
        ArcDirection::Ccw,
        POLICY,
    )
    .unwrap()
}

/// Compare finite floating-point observations of metrics within a scaled tolerance.
fn assert_close(left: f64, right: f64, context: &str) {
    let scale = 1.0_f64.max(left.abs()).max(right.abs());
    assert!(
        left.is_finite() && right.is_finite() && (left - right).abs() <= 2.0e-12 * scale,
        "{context}: exactCore={left:.17e}, hyperpath={right:.17e}"
    );
}

/// Check exact displacements, tangents and bounds alongside CORE lengths and axis predicates.
#[test]
fn line_path_segment_metric_direction_and_axis_facts_match() {
    let diagonal = line(-2, 3, 6, -3);
    assert_eq!(diagonal.length_squared(), r(100));
    assert_close(
        point2_distance_projection([-2, 3, 6, -3]).unwrap(),
        diagonal.euclidean_length().unwrap().to_f64_lossy().unwrap(),
        "line path length",
    );
    assert_eq!(diagonal.direction_vector(), p(8, -6));
    assert_eq!(diagonal.start_tangent(), p(8, -6));
    assert_eq!(diagonal.end_tangent(), p(8, -6));
    assert_eq!(diagonal.axis_length(POLICY), None);
    assert!(!line2_vertical([-2, 3, 6, -3]).unwrap());
    assert!(!line2_horizontal([-2, 3, 6, -3]).unwrap());

    let horizontal = line(9, 4, -3, 4);
    assert_eq!(horizontal.axis_length(POLICY), Some(r(12)));
    assert!(line2_horizontal([9, 4, -3, 4]).unwrap());
    assert_eq!(horizontal.bounds_min(), &p(-3, 4));
    assert_eq!(horizontal.bounds_max(), &p(9, 4));
}

/// Check reversal and a moved endpoint, including adjacent integers that
/// collapse to the same binary64 value. Both adapters receive the original integers.
#[test]
fn endpoint_equality_matches_core_segment_coincidence() {
    let beyond = 1_i64 << 53;
    let cases = [
        (7, [0, 0, 7, 3], true),
        (7, [7, 3, 0, 0], true),
        (7, [0, 0, 8, 3], false),
        (beyond, [0, 0, beyond + 1, 3], false),
    ];
    for (end, [x0, y0, x1, y1], expected) in cases {
        let first = line(0, 0, end, 3);
        let second = line(x0, y0, x1, y1);
        assert_eq!(second.start(), &p(x0, y0));
        assert_eq!(second.end(), &p(x1, y1));
        assert_eq!(
            first.same_endpoints(&second, POLICY),
            PredicateOutcome::decided(expected, Certainty::Exact, Escalation::Exact)
        );
        let coordinates = [0, 0, end, 3, x0, y0, x1, y1];
        assert_eq!(segment2_coincident(coordinates).unwrap(), expected);
    }
}

/// Compare every pair of directed segments in the 3 × 3 integer grid,
/// including all singleton and reversed segments. Sorted integer endpoints
/// give the reference independently of either geometry implementation.
#[test]
fn endpoint_sets_on_the_integer_grid() {
    let sites = [-1, 0, 1].map(|x| [-1, 0, 1].map(|y| [x, y])).concat();
    let mut segments = Vec::new();
    for &[x, y] in &sites {
        for &[u, v] in &sites {
            let mut key = [[x, y], [u, v]];
            key.sort_unstable();
            let segment = line(x, y, u, v);
            assert_eq!(segment.facts().endpoint_order, [x.cmp(&u), y.cmp(&v)]);
            segments.push(([x, y, u, v], key, segment));
        }
    }
    for &([x, y, u, v], key, ref a) in &segments {
        for &([r, s, t, w], other, ref b) in &segments {
            let input = [x, y, u, v, r, s, t, w];
            let expected = key == other;
            assert_eq!(segment2_coincident(input).unwrap(), expected, "{input:?}");
            for policy in [POLICY, PredicatePolicy::APPROXIMATE_512] {
                assert_eq!(
                    a.same_endpoints(b, policy),
                    PredicateOutcome::decided(expected, Certainty::Exact, Escalation::Exact),
                    "{input:?} {policy:?}"
                );
            }
        }
    }
}

/// Check that strict point order follows segment traversal in both directions.
#[test]
fn certified_axis_parameter_order_matches_core_between_predicate() {
    let forward = line(0, 0, 10, 0);
    let reverse = line(10, 0, 0, 0);
    assert_eq!(
        forward.compare_points_along(&p(2, 0), &p(8, 0), POLICY),
        SegmentParameterOrder::Before
    );
    assert!(between2([0, 0, 2, 0, 8, 0]).unwrap());
    assert_eq!(
        reverse.compare_points_along(&p(8, 0), &p(2, 0), POLICY),
        SegmentParameterOrder::Before
    );
    assert!(between2([10, 0, 8, 0, 2, 0]).unwrap());
    assert_eq!(
        forward.compare_points_along(&p(8, 0), &p(2, 0), POLICY),
        SegmentParameterOrder::After
    );
    assert_eq!(
        forward.compare_points_along(&p(4, 0), &p(4, 0), POLICY),
        SegmentParameterOrder::Equal
    );
}

/// Check a quarter circle against its chord, endpoint tangents and symbolic arc length.
#[test]
fn cardinal_arc_circle_geometry_and_symbolic_length_match() {
    let arc = CircularArc::cardinal(
        p(2, -3),
        r(5),
        CardinalPoint::East,
        CardinalPoint::North,
        ArcDirection::Ccw,
        POLICY,
    )
    .unwrap();
    assert_eq!(arc.start(), p(7, -3));
    assert_eq!(arc.end(), p(2, 2));
    assert_eq!(arc.chord_length_squared(), r(50));
    assert_close(
        point2_distance_projection([7, -3, 2, 2]).unwrap(),
        arc.chord_length_squared()
            .sqrt()
            .unwrap()
            .to_f64_lossy()
            .unwrap(),
        "arc chord",
    );
    assert_eq!(arc.start_tangent(), p(0, 5));
    assert_eq!(arc.end_tangent(), p(-5, 0));
    assert_close(
        2.5 * real::constant_projection(real::Constant::Pi).unwrap(),
        arc.exact_length().to_f64_lossy().unwrap(),
        "quarter-circle length",
    );
    assert_eq!(
        circle2_point_excess_projection(5, [2, -3, 7, -3]).unwrap(),
        0.0
    );
    assert_eq!(
        circle2_point_excess_projection(5, [2, -3, 2, 2]).unwrap(),
        0.0
    );
}

/// Check on-circle, interior and exterior queries against the zero set of the point distance.
#[test]
fn full_circle_point_membership_matches_core_signed_distance_zero_set() {
    let circle = full_circle(0, 5);
    for (x, y, expected, signed_distance) in [
        (3, 4, ExplicitArcPointClassification::OnArc, 0.0),
        (0, 0, ExplicitArcPointClassification::OffCircle, -5.0),
        (0, 6, ExplicitArcPointClassification::OffCircle, 1.0),
    ] {
        let hyper = circle.classify_point(&p(x, y), POLICY);
        assert_eq!(hyper, expected);
        let distance = circle2_point_excess_projection(5, [0, 0, x, y]).unwrap();
        assert_eq!(distance, signed_distance);
        assert_eq!(
            distance == 0.0,
            hyper == ExplicitArcPointClassification::OnArc
        );
    }
}

/// Compare diameter, supporting tangent and exterior segment with the corresponding metric signs.
#[test]
fn full_circle_segment_boundary_intersections_match() {
    let circle = full_circle(0, 5);
    let cases = [
        (-10, 0, 10, 0, LineExplicitArcIntersectionClass::Secant, -1),
        (-10, 5, 10, 5, LineExplicitArcIntersectionClass::Tangent, 0),
        (-10, 7, 10, 7, LineExplicitArcIntersectionClass::Disjoint, 1),
    ];
    for (x0, y0, x1, y1, expected, core_sign) in cases {
        let segment = line(x0, y0, x1, y1);
        let general = circle.intersect_segment(&segment, POLICY);
        let axis = circle.intersect_axis_aligned_segment(&segment, POLICY);
        assert_eq!(general.class, expected);
        assert_eq!(axis.class, expected);
        assert_eq!(
            circle2_segment_excess_sign(5, [0, 0, x0, y0, x1, y1]).unwrap(),
            core_sign
        );
    }
}

/// Check six circle relations, several of which have the same clamped separation.
#[test]
fn retained_circle_relation_matches_core_clamped_separation() {
    let base = full_circle(0, 5);
    let cases = [
        (0, 5, ExplicitCircleRelationClass::SameCircle, 0.0),
        (20, 5, ExplicitCircleRelationClass::Separate, 10.0),
        (10, 5, ExplicitCircleRelationClass::ExternallyTangent, 0.0),
        (6, 5, ExplicitCircleRelationClass::Secant, 0.0),
        (3, 2, ExplicitCircleRelationClass::InternallyTangent, 0.0),
        (1, 2, ExplicitCircleRelationClass::Contained, 0.0),
    ];
    for (center_x, radius, expected, separation) in cases {
        let other = full_circle(center_x, radius);
        assert_eq!(other.center(), &p(center_x, 0));
        assert_eq!(other.radius(), &r(radius));
        let report = base.classify_circle_relation(&other, POLICY);
        assert_eq!(report.class, expected);
        assert_close(
            disk2_gap_projection(5, radius, [0, 0, center_x, 0]).unwrap(),
            separation,
            "circle separation",
        );
    }
}

/// A negative segment-to-center distance excess permits zero, one or two boundary hits.
#[test]
fn disk_penetration_preserves_distinct_segment_boundary_contacts() {
    use LineExplicitArcIntersectionClass::{Disjoint, OneTransversePoint, Secant};

    let circle = full_circle(0, 5);
    for (start, end, class, points) in [
        (-1, 1, Disjoint, vec![]),
        (0, 10, OneTransversePoint, vec![p(5, 0)]),
        (-10, 10, Secant, vec![p(-5, 0), p(5, 0)]),
    ] {
        let segment = line(start, 0, end, 0);
        assert_eq!(
            circle2_segment_excess_sign(5, [0, 0, start, 0, end, 0]).unwrap(),
            -1
        );
        for hit in [
            circle.intersect_segment(&segment, POLICY),
            circle.intersect_axis_aligned_segment(&segment, POLICY),
        ] {
            assert_eq!(hit.class, class);
            assert_eq!(hit.points.len(), points.len());
            assert!(points.iter().all(|point| hit.points.contains(point)));
        }
    }
}
