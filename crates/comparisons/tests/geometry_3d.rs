//! Compare spatial predicates on small integer fixtures with the external exactCorelib oracle.
//! The Hyper calls use strict decisions and also exercise the benchmark policy on
//! fixed triangle inputs. Distance and determinant comparisons use finite binary64
//! views, while the incidence and orientation checks compare discrete relations.
//! The ignored cases retain independent expectations for known external-oracle failures.

use std::cmp::Ordering;

use exactcore_hyper_comparison::{
    determinants::{determinant3_projection, orientation3},
    metrics, spatial, triangles,
};
use hyperlattice::{Matrix3, Point3, Real};
use hyperlimit::{
    Plane3, PlaneSegmentRelation, PlaneSide, PointSegmentLocation, PredicatePolicy,
    Segment3Intersection, SegmentTriangleIntersection, Sign, Triangle3Location,
    classify_plane_segment, classify_point_oriented_plane, classify_point_plane,
    classify_point_segment3, classify_point_triangle3, classify_segment_triangle3_intersection,
    classify_segment3_intersection, classify_triangle_triangle3,
    compare_point_line3_distance_squared, compare_point_plane_distance_squared,
    compare_point_segment3_distance_squared, orient3, point_on_segment3, point_plane_value,
};
use proptest::prelude::*;

/// Require certified predicate decisions for the authored rational coordinates.
const POLICY: PredicatePolicy = PredicatePolicy::STRICT;

/// Lift three signed integer fixture coordinates exactly.
fn p(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}

/// Unpack four consecutive Cartesian triples in the order consumed by the native oracle.
fn points4(coordinates: [i64; 12]) -> [Point3; 4] {
    [
        p(coordinates[0], coordinates[1], coordinates[2]),
        p(coordinates[3], coordinates[4], coordinates[5]),
        p(coordinates[6], coordinates[7], coordinates[8]),
        p(coordinates[9], coordinates[10], coordinates[11]),
    ]
}

/// Encode the three Hyper signs using the native orientation convention.
fn sign_number(sign: Sign) -> i32 {
    match sign {
        Sign::Negative => -1,
        Sign::Zero => 0,
        Sign::Positive => 1,
    }
}

/// Encode below, on and above as the signed native plane-side result.
fn plane_side_number(side: PlaneSide) -> i32 {
    match side {
        PlaneSide::Below => -1,
        PlaneSide::On => 0,
        PlaneSide::Above => 1,
    }
}

/// Require finite binary64 views within 3e-12 times the larger magnitude or one.
fn assert_close(left: f64, right: f64, context: &str) {
    let scale = 1.0_f64.max(left.abs()).max(right.abs());
    assert!(
        left.is_finite() && right.is_finite() && (left - right).abs() <= 3.0e-12 * scale,
        "{context}: exactCore={left:.17e}, Hyper={right:.17e}"
    );
}

/// Construct the oriented plane through a, b and c using the unnormalized cross product.
/// The distance fixtures supply noncollinear sites.
fn plane_from_points(a: &Point3, b: &Point3, c: &Point3) -> Plane3 {
    let normal = (b - a).cross(&(c - a));
    let offset = -normal.dot(&a.to_vector());
    Plane3 {
        normal: Point3::new(
            normal.0[0].clone(),
            normal.0[1].clone(),
            normal.0[2].clone(),
        ),
        offset,
    }
}

/// Return a lossy binary64 view of the norm of the exact displacement for oracle comparison.
fn point_distance_hyper(a: &Point3, b: &Point3) -> f64 {
    (a - b).magnitude().unwrap().to_f64_lossy().unwrap()
}

/// Divide the parallelogram area by the length of the nonzero line direction, then convert to binary64.
fn line_distance_hyper(a: &Point3, b: &Point3, query: &Point3) -> f64 {
    let direction = b - a;
    let offset = query - a;
    let numerator = direction.cross(&offset).magnitude().unwrap();
    (numerator / direction.magnitude().unwrap())
        .unwrap()
        .to_f64_lossy()
        .unwrap()
}

/// Use an endpoint distance outside the open projection interval and the line distance inside.
/// The integer fixtures have decidable projection order. A collapsed segment selects its first endpoint.
fn segment_distance_hyper(a: &Point3, b: &Point3, query: &Point3) -> f64 {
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

/// Divide the absolute plane equation by the length of its nonzero normal and convert to binary64.
fn plane_distance_hyper(plane: &Plane3, query: &Point3) -> f64 {
    let numerator = point_plane_value(plane, query).abs();
    let denominator = plane.normal.to_vector().magnitude().unwrap();
    (numerator / denominator).unwrap().to_f64_lossy().unwrap()
}

#[test]
/// Check orientation and the signed determinant (six times oriented volume) on four tetrahedra.
fn orientation_and_signed_tetrahedral_volume_match() {
    let cases = [
        [0, 0, 0, 4, 0, 0, 0, 5, 0, 0, 0, 6],
        [0, 0, 0, 0, 5, 0, 4, 0, 0, 0, 0, 6],
        [1, 2, 3, 4, -2, 5, -3, 1, 7, 9, -4, 2],
        [0, 0, 0, 4, 0, 0, 0, 5, 0, 2, 2, 0],
    ];
    for coordinates in cases {
        let [a, b, c, d] = points4(coordinates);
        let hyper_sign = orient3(&a, &b, &c, &d, POLICY).value().unwrap();
        assert_eq!(orientation3(coordinates).unwrap(), sign_number(hyper_sign));

        let rows = [
            [&a.x - &d.x, &a.y - &d.y, &a.z - &d.z],
            [&b.x - &d.x, &b.y - &d.y, &b.z - &d.z],
            [&c.x - &d.x, &c.y - &d.y, &c.z - &d.z],
        ];
        let hyper_volume = Matrix3::new(rows).determinant().to_f64_lossy().unwrap();
        assert_close(
            determinant3_projection(coordinates).unwrap(),
            hyper_volume,
            "signed tetrahedral determinant",
        );
    }
}

#[test]
/// Compare supporting lines for a point intersection, distinct parallel lines, coincidence and skew.
fn line3_incidence_parallel_skew_and_intersection_dimension_match() {
    let cases = [
        ([0, 0, 0, 4, 0, 0, 0, -2, 0, 0, 2, 0], 0),
        ([0, 0, 0, 4, 0, 0, 0, 1, 0, 4, 1, 0], -1),
        ([0, 0, 0, 4, 0, 0, 2, 0, 0, 8, 0, 0], 1),
        ([0, 0, 0, 4, 0, 0, 0, 0, 1, 0, 2, 1], -1),
    ];
    for (coordinates, expected_dimension) in cases {
        let [a, b, c, d] = points4(coordinates);
        let first_direction = b.clone() - &a;
        let second_direction = d.clone() - &c;
        let parallel = first_direction.cross(&second_direction).norm_squared() == Real::zero();
        let c_on_first = classify_point_segment3(&a, &b, &c, POLICY).value().unwrap()
            != PointSegmentLocation::OffLine;
        let d_on_first = classify_point_segment3(&a, &b, &d, POLICY).value().unwrap()
            != PointSegmentLocation::OffLine;
        let coincident = c_on_first && d_on_first;
        let skew = orient3(&a, &b, &c, &d, POLICY)
            .value()
            .expect("integer line coplanarity")
            != Sign::Zero;

        assert_eq!(spatial::line3_parallel(coordinates).unwrap(), parallel);
        assert_eq!(spatial::line3_skew(coordinates).unwrap(), skew);
        assert_eq!(spatial::line3_coincident(coordinates).unwrap(), coincident);
        assert_eq!(
            spatial::line3_reported_dimension(coordinates).unwrap(),
            expected_dimension
        );

        assert_eq!(
            expected_dimension,
            if coincident {
                1
            } else if skew || parallel {
                -1
            } else {
                0
            }
        );
    }

    let point_case = [0, 0, 0, 4, 0, 0, 9, 0, 0];
    assert!(spatial::line3_contains(point_case).unwrap());
}

#[test]
/// Compare closed membership, intersection dimension, equality and coplanarity with six spatial segment relations.
fn segment3_point_and_intersection_topology_match() {
    let point_cases = [
        ([0, 0, 0, 6, 6, 6, 3, 3, 3], PointSegmentLocation::OnSegment),
        (
            [0, 0, 0, 6, 6, 6, 0, 0, 0],
            PointSegmentLocation::OnEndpoint,
        ),
        (
            [0, 0, 0, 6, 6, 6, 9, 9, 9],
            PointSegmentLocation::CollinearOutside,
        ),
        ([0, 0, 0, 6, 6, 6, 3, 3, 4], PointSegmentLocation::OffLine),
    ];
    for (coordinates, expected) in point_cases {
        let a = p(coordinates[0], coordinates[1], coordinates[2]);
        let b = p(coordinates[3], coordinates[4], coordinates[5]);
        let query = p(coordinates[6], coordinates[7], coordinates[8]);
        let hyper = classify_point_segment3(&a, &b, &query, POLICY)
            .value()
            .unwrap();
        assert_eq!(hyper, expected);
        assert_eq!(
            spatial::segment3_contains(coordinates).unwrap(),
            point_on_segment3(&a, &b, &query, POLICY).value().unwrap(),
        );
    }

    let cases = [
        (
            [0, 0, 0, 6, 0, 0, 3, -3, 0, 3, 3, 0],
            Segment3Intersection::Proper,
        ),
        (
            [0, 0, 0, 6, 0, 0, 6, 0, 0, 6, 3, 0],
            Segment3Intersection::EndpointTouch,
        ),
        (
            [0, 0, 0, 6, 0, 0, 2, 0, 0, 8, 0, 0],
            Segment3Intersection::CollinearOverlap,
        ),
        (
            [0, 0, 0, 6, 0, 0, 6, 0, 0, 0, 0, 0],
            Segment3Intersection::Identical,
        ),
        (
            [0, 0, 0, 2, 0, 0, 3, 1, 0, 7, 1, 0],
            Segment3Intersection::CoplanarDisjoint,
        ),
        (
            [0, 0, 0, 6, 0, 0, 3, -3, 1, 3, 3, 1],
            Segment3Intersection::SkewDisjoint,
        ),
    ];
    for (coordinates, expected) in cases {
        let [a, b, c, d] = points4(coordinates);
        let hyper = classify_segment3_intersection(&a, &b, &c, &d, POLICY)
            .value()
            .unwrap();
        assert_eq!(hyper, expected);
        let dimension = match hyper {
            Segment3Intersection::SkewDisjoint | Segment3Intersection::CoplanarDisjoint => -1,
            Segment3Intersection::Proper | Segment3Intersection::EndpointTouch => 0,
            Segment3Intersection::CollinearOverlap | Segment3Intersection::Identical => 1,
        };
        assert_eq!(
            spatial::segment3_reported_dimension(coordinates).unwrap(),
            dimension
        );
        assert_eq!(
            spatial::segment3_coincident(coordinates).unwrap(),
            hyper == Segment3Intersection::Identical
        );
        assert_eq!(
            spatial::segment3_coplanar(coordinates).unwrap(),
            hyper != Segment3Intersection::SkewDisjoint
        );
    }
}

#[test]
/// Check side, incidence and intersection dimensions against a coordinate plane for points, lines, segments and other planes.
fn plane_point_line_segment_and_plane_relations_match() {
    let plane_points = [p(0, 0, 0), p(4, 0, 0), p(0, 4, 0)];
    let plane = plane_from_points(&plane_points[0], &plane_points[1], &plane_points[2]);
    for [x, y, z] in [[1, 1, -3], [2, 2, 0], [1, 1, 5]] {
        let query = p(x, y, z);
        let coordinates = [0, 0, 0, 4, 0, 0, 0, 4, 0, x, y, z];
        let hyper = classify_point_plane(&query, &plane, POLICY)
            .value()
            .unwrap();
        assert_eq!(
            spatial::plane3_contains_point(coordinates).unwrap(),
            hyper == PlaneSide::On
        );
        assert_eq!(
            spatial::plane3_side(coordinates).unwrap(),
            plane_side_number(hyper)
        );

        let oriented = classify_point_oriented_plane(
            &plane_points[0],
            &plane_points[1],
            &plane_points[2],
            &query,
            POLICY,
        )
        .value()
        .unwrap();
        assert_eq!(
            orientation3(coordinates[..12].try_into().unwrap()).unwrap(),
            plane_side_number(oriented)
        );
    }

    let line_cases = [
        ([1, 1, 0], [3, 1, 0], PlaneSegmentRelation::Coplanar, 1),
        ([1, 1, -2], [1, 1, 3], PlaneSegmentRelation::Crossing, 0),
        ([1, 1, 2], [3, 1, 2], PlaneSegmentRelation::Above, -1),
    ];
    for (start, end, expected, core_dimension) in line_cases {
        let start_point = p(start[0], start[1], start[2]);
        let end_point = p(end[0], end[1], end[2]);
        let coordinates = [
            0, 0, 0, 4, 0, 0, 0, 4, 0, start[0], start[1], start[2], end[0], end[1], end[2],
        ];
        let hyper = classify_plane_segment(&plane, &start_point, &end_point, POLICY)
            .value()
            .unwrap();
        assert_eq!(hyper, expected);
        assert_eq!(
            spatial::plane3_contains_line(coordinates).unwrap(),
            hyper == PlaneSegmentRelation::Coplanar,
        );
        assert_eq!(
            spatial::plane3_line_reported_dimension(coordinates).unwrap(),
            core_dimension
        );
    }

    let segment_cases = [
        ([1, 1, -2], [1, 1, 3], PlaneSegmentRelation::Crossing, 0),
        ([1, 1, 0], [3, 1, 0], PlaneSegmentRelation::Coplanar, 1),
        ([1, 1, 0], [1, 1, 3], PlaneSegmentRelation::EndpointTouch, 0),
        ([1, 1, 2], [1, 1, 3], PlaneSegmentRelation::Above, -1),
    ];
    for (start, end, expected, core_dimension) in segment_cases {
        let start_point = p(start[0], start[1], start[2]);
        let end_point = p(end[0], end[1], end[2]);
        let coordinates = [
            0, 0, 0, 4, 0, 0, 0, 4, 0, start[0], start[1], start[2], end[0], end[1], end[2],
        ];
        let hyper = classify_plane_segment(&plane, &start_point, &end_point, POLICY)
            .value()
            .unwrap();
        assert_eq!(hyper, expected);
        assert_eq!(
            spatial::plane3_contains_segment(coordinates).unwrap(),
            hyper == PlaneSegmentRelation::Coplanar
        );
        assert_eq!(
            spatial::plane3_segment_reported_dimension(coordinates).unwrap(),
            core_dimension
        );
    }

    let parallel_distinct = [0, 0, 0, 4, 0, 0, 0, 4, 0, 0, 0, 1, 4, 0, 1, 0, 4, 1];
    assert!(spatial::plane3_parallel(parallel_distinct).unwrap());
    assert_eq!(
        spatial::plane3_reported_dimension(parallel_distinct).unwrap(),
        -1
    );

    let transverse = [0, 0, 0, 4, 0, 0, 0, 4, 0, 1, 0, 0, 1, 4, 0, 1, 0, 4];
    assert!(!spatial::plane3_parallel(transverse).unwrap());
    assert_eq!(spatial::plane3_reported_dimension(transverse).unwrap(), 1);
}

#[test]
/// Compare four finite distance views and independently check squared distances 25, 25 and 49 under strict policy.
fn point_line_segment_and_plane_distances_match_with_predicates() {
    let point_coordinates = [0, 0, 0, 3, 4, 12];
    assert_close(
        metrics::point3_distance_projection(point_coordinates).unwrap(),
        point_distance_hyper(&p(0, 0, 0), &p(3, 4, 12)),
        "point3 distance",
    );

    let line_coordinates = [0, 0, 0, 0, 0, 5, 3, 4, 2];
    let line_start = p(0, 0, 0);
    let line_end = p(0, 0, 5);
    let line_query = p(3, 4, 2);
    assert_close(
        metrics::line3_point_distance_projection(line_coordinates).unwrap(),
        line_distance_hyper(&line_start, &line_end, &line_query),
        "line3-point distance",
    );
    assert_eq!(
        compare_point_line3_distance_squared(
            &line_query,
            &line_start,
            &line_end,
            &25.into(),
            POLICY
        )
        .value(),
        Some(Ordering::Equal),
    );

    let segment_coordinates = [0, 0, 0, 0, 0, 5, 3, 4, 5];
    let segment_query = p(3, 4, 5);
    assert_close(
        metrics::segment3_point_distance_projection(segment_coordinates).unwrap(),
        segment_distance_hyper(&line_start, &line_end, &segment_query),
        "segment3-point distance",
    );
    assert_eq!(
        compare_point_segment3_distance_squared(
            &segment_query,
            &line_start,
            &line_end,
            &25.into(),
            POLICY,
        )
        .value(),
        Some(Ordering::Equal),
    );

    let plane_coordinates = [0, 0, 0, 4, 0, 0, 0, 4, 0, 3, 4, 7];
    let plane = plane_from_points(&p(0, 0, 0), &p(4, 0, 0), &p(0, 4, 0));
    let plane_query = p(3, 4, 7);
    assert_close(
        metrics::plane3_point_distance_projection(plane_coordinates).unwrap(),
        plane_distance_hyper(&plane, &plane_query),
        "plane3-point distance",
    );
    assert_eq!(
        compare_point_plane_distance_squared(&plane_query, &plane, &49.into(), POLICY),
        hyperlimit::PredicateOutcome::decided(
            hyperlimit::PlaneDistanceComparison::Distance(Ordering::Equal),
            hyperlimit::Certainty::Exact,
            hyperlimit::Escalation::Exact,
        ),
    );
}

/// The line through D and E meets z = 0 at (3,4,0), where 17x + 13y = 103 < 221.
/// Both endpoints lie above the plane. Even the forward ray from D misses.
#[test]
fn triangle_line_hit_behind_the_segment_is_a_distinct_workload() {
    let coordinates = [0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 4, 2, 3, 4, 19];
    assert!(!triangles::reports_segment_hit(coordinates).unwrap());
    assert!(triangles::reports_line_hit(coordinates).unwrap());
}

/// CORE T9. At z = 1 the whole line misses z = 0, including when its
/// direction is parallel to an edge. Only the oblique control reports a miss.
#[test]
fn triangle_line_reports_hits_in_a_separate_parallel_plane() {
    for (dx, dy, observed) in [(0, 1, true), (1, -1, true), (1, 0, true), (1, 1, false)] {
        let mut sites = [0, 0, 0, 6, 0, 0, 0, 6, 0, 1, 1, 1, 1 + dx, 1 + dy, 1];
        for _ in 0..2 {
            assert_eq!(spatial::plane3_line_reported_dimension(sites), Ok(-1));
            assert_eq!(triangles::reports_segment_hit(sites), Ok(false));
            assert_eq!(triangles::reports_line_hit(sites), Ok(observed));
            sites[9..].rotate_left(3);
        }
    }
}

/// CORE T10. On y = x + k, the closed triangle cuts out the interval
/// max(0, −k) ≤ x ≤ (6 − k)/2. All hits also lie in the segment −1 ≤ x ≤ 5.
/// A vertex crossing disappears and a separated line produces a false hit.
#[test]
fn triangle_coplanar_reports_invert_vertex_and_disjoint_cases() {
    for (k, expected, observed) in [
        (-1, true, true),
        (0, true, false),
        (1, true, true),
        (8, false, true),
    ] {
        let mut sites = [0, 0, 0, 6, 0, 0, 0, 6, 0, -1, k - 1, 0, 5, k + 5, 0];
        assert_eq!(2 * 0.max(-k) <= 6 - k, expected);
        for _ in 0..2 {
            assert_eq!(triangles::reports_line_hit(sites), Ok(observed));
            assert_eq!(triangles::reports_segment_hit(sites), Ok(observed));
            sites[9..].rotate_left(3);
        }
    }
}

/// Pin the C operation numbers, point domains and expected Booleans independently
/// of the shared dispatcher. The retired IDs must never pick up the new inputs.
#[test]
fn triangle_catalog_preserves_domains_across_measurement_paths() {
    use exactcore_hyper_comparison::{PreparedBenchmark, TriangleBenchmark};
    for (operation, (name, [x, y, z], expected)) in [
        ("is_coplanar", [3, 4, -2], false),
        ("contains", [3, 0, 0], true),
        ("on_edge", [0, 4, 0], true),
        ("inside", [3, 4, 0], true),
        ("intersects_segment", [3, 4, -2], true),
        ("intersects_line", [3, 4, 2], true),
        ("intersects_triangle", [3, 4, -2], true),
    ]
    .into_iter()
    .enumerate()
    {
        let id = format!("geometry3.triangle_{name}");
        let query = TriangleBenchmark::from_id(&id).unwrap();
        let coordinates = [0, 0, 0, 13, 0, 0, 0, 17, 0, x, y, z, 3, 4, 19, 19, 19, 3];
        assert_eq!(query as usize, operation);
        let n = [12, 12, 12, 12, 15, 15, 18][operation];
        assert_eq!(query.coordinates().len(), n, "{name}");
        assert_eq!(query.coordinates(), &coordinates[..n]);
        assert_eq!(query.expected(), expected);
        let oracle = query.oracle_runner();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let hyper = query.hyper_runner(policy);
            for _ in 0..2 {
                assert_eq!(oracle(), expected);
                assert_eq!(hyper(), expected);
            }
        }
        PreparedBenchmark::new(&id)
            .unwrap()
            .run_iterations(2)
            .unwrap();
        let archived = format!("geometry3.triangle_relation_{operation}");
        assert!(PreparedBenchmark::new(&archived).is_err());
        #[cfg(feature = "memory-profile")]
        {
            use exactcore_hyper_comparison::HyperMemoryOperation;
            HyperMemoryOperation::new(&id).unwrap().run_iterations(2);
            assert!(HyperMemoryOperation::new(&archived).is_err());
        }
    }
}

#[test]
/// Check planar location and three transverse segment cases, then a noncoplanar triangle pair with nonempty intersection.
fn triangle3_point_and_noncoplanar_intersections_match() {
    let base = [0, 0, 0, 6, 0, 0, 0, 6, 0];
    let point_cases = [
        ([1, 1, 0], Triangle3Location::Inside),
        ([3, 0, 0], Triangle3Location::OnEdge),
        ([0, 0, 0], Triangle3Location::OnVertex),
        ([5, 5, 0], Triangle3Location::Outside),
        ([1, 1, 2], Triangle3Location::OffPlane),
    ];
    for (query, expected) in point_cases {
        let a = p(0, 0, 0);
        let b = p(6, 0, 0);
        let c = p(0, 6, 0);
        let q = p(query[0], query[1], query[2]);
        let hyper = classify_point_triangle3(&a, &b, &c, &q, POLICY)
            .value()
            .unwrap();
        assert_eq!(hyper, expected);
        let coordinates = [
            base[0], base[1], base[2], base[3], base[4], base[5], base[6], base[7], base[8],
            query[0], query[1], query[2],
        ];
        assert_eq!(
            triangles::coplanar(coordinates).unwrap(),
            hyper != Triangle3Location::OffPlane
        );
        if hyper != Triangle3Location::OffPlane {
            assert_eq!(
                triangles::reports_containment(coordinates).unwrap(),
                !matches!(
                    hyper,
                    Triangle3Location::Outside | Triangle3Location::Degenerate
                ),
            );
            assert_eq!(
                triangles::on_edge(coordinates).unwrap(),
                matches!(
                    hyper,
                    Triangle3Location::OnEdge | Triangle3Location::OnVertex
                ),
            );
            assert_eq!(
                triangles::reports_interior(coordinates).unwrap(),
                hyper == Triangle3Location::Inside
            );
        }
    }

    let segment_cases = [
        (
            [1, 1, -2, 1, 1, 2],
            SegmentTriangleIntersection::Proper,
            true,
        ),
        (
            [0, 0, -2, 0, 0, 2],
            SegmentTriangleIntersection::BoundaryTouch,
            true,
        ),
        (
            [8, 8, -2, 8, 8, 2],
            SegmentTriangleIntersection::Disjoint,
            false,
        ),
    ];
    for (segment, expected, intersects) in segment_cases {
        let (a, b, c) = (p(0, 0, 0), p(6, 0, 0), p(0, 6, 0));
        let start = p(segment[0], segment[1], segment[2]);
        let end = p(segment[3], segment[4], segment[5]);
        let hyper = classify_segment_triangle3_intersection(&start, &end, &a, &b, &c, POLICY)
            .value()
            .unwrap();
        assert_eq!(hyper, expected);
        let coordinates = [
            0, 0, 0, 6, 0, 0, 0, 6, 0, segment[0], segment[1], segment[2], segment[3], segment[4],
            segment[5],
        ];
        assert_eq!(
            triangles::reports_segment_hit(coordinates).unwrap(),
            intersects
        );
        assert_eq!(
            triangles::reports_line_hit(coordinates).unwrap(),
            intersects,
            "for these noncoplanar cases the spanning segment contains the line/triangle event",
        );
    }

    let first = [0, 0, 0, 6, 0, 0, 0, 6, 0];
    let second = [1, 1, -2, 1, 1, 2, 4, 1, 0];
    let coordinates: [i64; 18] = [first, second].concat().try_into().unwrap();
    let a = p(0, 0, 0);
    let b = p(6, 0, 0);
    let c = p(0, 6, 0);
    let d = p(1, 1, -2);
    let e = p(1, 1, 2);
    let f = p(4, 1, 0);
    let hyper = classify_triangle_triangle3(&a, &b, &c, &d, &e, &f, POLICY)
        .value()
        .unwrap();
    assert!(hyper.relation.intersects());
    assert!(triangles::reports_triangle_hit(coordinates).unwrap());
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    #[test]
    /// Compare orientation signs for four integer sites with each coordinate in the inclusive range −1000 to 1000.
    fn integer_orientation3_properties_match(coordinates in prop::array::uniform12(-1_000_i64..=1_000)) {
        let [a, b, c, d] = points4(coordinates);
        let hyper = orient3(&a, &b, &c, &d, POLICY).value().unwrap();
        prop_assert_eq!(orientation3(coordinates).unwrap(), sign_number(hyper));
    }
}

#[test]
#[ignore = "known exactCorelib Plane3d::isCoincident predicate is inverted"]
/// Retain the expected two-dimensional intersection of identical coordinate planes.
fn exactcore_identical_planes_do_not_report_coincidence() {
    let coordinates = [0, 0, 0, 4, 0, 0, 0, 4, 0, 0, 0, 0, 4, 0, 0, 0, 4, 0];
    assert_eq!(spatial::plane3_reported_dimension(coordinates).unwrap(), 2);
}

#[test]
#[ignore = "known exactCorelib Plane3d::isCoincident can label transverse planes coincident"]
/// Retain the expected line intersection of transverse planes through the origin.
fn exactcore_transverse_origin_planes_report_wrong_dimension() {
    let minimal = [0, 0, 0, 4, 0, 0, 0, 4, 0, 0, 0, 0, 0, 4, 0, 0, 0, 4];
    let archived = [0, 0, 0, 13, 0, 0, 0, 17, 0, 4, 5, -2, 4, 5, 19, 0, 0, 7];
    assert_eq!(
        [minimal, archived].map(|points| spatial::plane3_reported_dimension(points).unwrap()),
        [1, 1]
    );
}

#[test]
#[ignore = "known exactCorelib coplanar Triangle3d intersection treats -1 as true"]
/// Require an empty intersection for a coplanar segment wholly outside the triangle.
fn exactcore_disjoint_coplanar_triangle_and_segment_report_intersection() {
    let coordinates = [0, 0, 0, 6, 0, 0, 0, 6, 0, 8, 8, 0, 9, 8, 0];
    assert!(!triangles::reports_segment_hit(coordinates).unwrap());
}

#[test]
#[ignore = "known exactCorelib Triangle3d::do_intersect uses dimensions as booleans"]
/// Require two disjoint triangles in parallel planes to have empty intersection.
fn exactcore_disjoint_triangles_report_intersection() {
    let coordinates = [0, 0, 0, 6, 0, 0, 0, 6, 0, 10, 10, 3, 16, 10, 3, 10, 16, 3];
    assert!(!triangles::reports_triangle_hit(coordinates).unwrap());
}

/// DE lies above z = 0 but its extension hits the plane. DEF is x = 4,
/// so the two planes meet in a line. The archived DEF passed through the
/// origin, triggering the oracle's false coincidence on transverse planes.
#[test]
fn plane_benchmark_distinguishes_a_line_from_its_positive_height_segment() {
    let coordinates = [0, 0, 0, 13, 0, 0, 0, 17, 0, 4, 5, 2, 4, 5, 19, 4, 0, 7];
    assert_eq!(
        spatial::plane3_line_reported_dimension(coordinates[..15].try_into().unwrap()).unwrap(),
        0
    );
    assert_eq!(
        spatial::plane3_segment_reported_dimension(coordinates[..15].try_into().unwrap()).unwrap(),
        -1
    );
    assert_eq!(spatial::plane3_reported_dimension(coordinates).unwrap(), 1);
    for id in [
        "geometry3.plane_line_dimension",
        "geometry3.plane_segment_dimension",
        "geometry3.plane_plane_dimension",
    ] {
        exactcore_hyper_comparison::PreparedBenchmark::new(id)
            .unwrap()
            .run_iterations(2)
            .unwrap();
    }
}

/// Repeated endpoints and a collinear plane previously made CORE divide
/// by zero. Only the closed segment still defines a distance.
#[test]
fn spatial_metrics_check_support_before_native_division() {
    let collapsed = [3, 4, 12, 3, 4, 12, 0, 0, 0];
    assert_eq!(
        metrics::line3_point_distance_projection(collapsed)
            .unwrap_err()
            .status,
        -3
    );
    assert_eq!(spatial::line3_contains(collapsed).unwrap_err().status, -3);
    assert_eq!(
        metrics::segment3_point_distance_projection(collapsed),
        Ok(13.0)
    );
    assert_eq!(spatial::segment3_contains(collapsed), Ok(false));
    assert_eq!(
        spatial::segment3_contains([3, 4, 12, 3, 4, 12, 3, 4, 12]),
        Ok(true)
    );
    let collinear = [0, 0, 0, 1, 2, 3, 2, 4, 6, 0, 0, 1];
    assert_eq!(
        metrics::plane3_point_distance_projection(collinear)
            .unwrap_err()
            .status,
        -3
    );
    assert_eq!(
        spatial::plane3_contains_point(collinear)
            .unwrap_err()
            .status,
        -3
    );
    assert_eq!(spatial::plane3_side(collinear).unwrap_err().status, -3);
    for pair in [
        [0, 0, 0, 0, 0, 0, 1, 0, 0, 2, 0, 0],
        [1, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0],
    ] {
        assert_eq!(
            spatial::line3_reported_dimension(pair).unwrap_err().status,
            -3
        );
    }
    let invalid = [0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 2, 3, 1, 2, 3, 2, 4, 6];
    let line = invalid[..15].try_into().unwrap();
    assert_eq!(spatial::plane3_contains_line(line).unwrap_err().status, -3);
    assert_eq!(
        spatial::plane3_line_reported_dimension(line)
            .unwrap_err()
            .status,
        -3
    );
    assert_eq!(spatial::plane3_parallel(invalid).unwrap_err().status, -3);
    assert_eq!(
        spatial::plane3_reported_dimension(invalid)
            .unwrap_err()
            .status,
        -3
    );
}

/// The XY determinant m(m−2) − (m−1)² is exactly −1 even though all
/// three positive coordinates round to the same binary64 value.
#[test]
fn spatial_projections_keep_small_normals_and_round_ties_to_even() {
    let m = i64::MAX;
    let plane = [0, 0, 0, m, m - 1, 0, m - 1, m - 2, 0, 0, 0, 7];
    assert_eq!(spatial::plane3_side(plane), Ok(-1));
    assert_eq!(metrics::plane3_point_distance_projection(plane), Ok(7.0));
    assert_eq!(
        metrics::line3_point_distance_projection([0, 0, 0, 0, 0, 1, 3, 4, 7]),
        Ok(5.0)
    );
    let b = 1_i64 << 53;
    for (x, rounded) in [(b + 1, b), (b + 3, b + 4)] {
        assert_eq!(
            metrics::point3_distance_projection([0, 0, 0, x, 0, 0]),
            Ok(rounded as f64)
        );
    }
    // The cross product with the query has unit length.
    assert_eq!(
        metrics::line3_point_distance_projection([0, 0, 0, b, 1, 0, 1, 0, 0]),
        Ok(1.0 / b as f64)
    );
}

/// The only shared point is (1,0,0). In either operand order, CORE
/// assigns positive length to this zero-dimensional intersection.
#[test]
fn singleton_spatial_segment_reports_excess_dimension() {
    for (coordinates, expected) in [
        (
            [1, 0, 0, 1, 0, 0, 0, 0, 0, 3, 0, 0],
            Segment3Intersection::EndpointTouch,
        ),
        (
            [0, 0, 0, 3, 0, 0, 1, 0, 0, 1, 0, 0],
            Segment3Intersection::EndpointTouch,
        ),
        (
            [1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0],
            Segment3Intersection::Identical,
        ),
    ] {
        let [a, b, c, d] = points4(coordinates);
        assert_eq!(
            classify_segment3_intersection(&a, &b, &c, &d, POLICY)
                .value()
                .unwrap(),
            expected
        );
        assert_eq!(spatial::segment3_reported_dimension(coordinates), Ok(1));
    }
    let plane = plane_from_points(&p(0, 0, 0), &p(1, 0, 0), &p(0, 1, 0));
    let q = p(1, 0, 0);
    assert_eq!(
        classify_plane_segment(&plane, &q, &q, POLICY)
            .value()
            .unwrap(),
        PlaneSegmentRelation::Coplanar
    );
    let pair = [0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 0, 0, 1, 0, 0];
    assert_eq!(spatial::plane3_contains_segment(pair), Ok(true));
    assert_eq!(spatial::plane3_segment_reported_dimension(pair), Ok(1));
}

/// Keep the native responses visible alongside the ignored geometric
/// expectations. The XY plane meets itself in a plane and YZ in a line.
#[test]
fn native_plane_dimensions_reverse_origin_coincidence() {
    let same = [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0];
    let crossing = [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1];
    assert_eq!(spatial::plane3_parallel(same), Ok(true));
    assert_eq!(spatial::plane3_reported_dimension(same), Ok(-1));
    assert_eq!(spatial::plane3_parallel(crossing), Ok(false));
    assert_eq!(spatial::plane3_reported_dimension(crossing), Ok(2));
}

/// CORE accepted a collinear triangle, a line with no direction and
/// an off-plane interior query with native assertions disabled.
#[test]
fn invalid_spatial_triangle_inputs_are_not_boolean_reports() {
    let collapsed = [0, 0, 0, 1, 2, 3, 2, 4, 6, 1, 1, 2];
    assert_eq!(triangles::coplanar(collapsed).unwrap_err().status, -3);
    assert_eq!(
        triangles::reports_containment(collapsed)
            .unwrap_err()
            .status,
        -3
    );
    let bad = [0, 0, 0, 1, 0, 0, 0, 1, 0, 2, 2, 1, 2, 2, 1, 3, 1, 2];
    let linear = bad[..15].try_into().unwrap();
    assert_eq!(triangles::reports_line_hit(linear).unwrap_err().status, -3);
    assert_eq!(triangles::reports_segment_hit(linear), Ok(false));
    assert_eq!(triangles::reports_triangle_hit(bad).unwrap_err().status, -3);
    let above = [0, 0, 0, 6, 0, 0, 0, 6, 0, 1, 1, 2];
    assert_eq!(triangles::coplanar(above), Ok(false));
    assert_eq!(triangles::reports_interior(above).unwrap_err().status, -3);
    assert_eq!(triangles::reports_containment(above), Ok(true));
    assert_eq!(triangles::on_edge(above), Ok(false));
}

/// Translating the unit right triangle to z = 1 puts CORE's viewpoint
/// on its first vertex. The query stays outside since 2 + 2 > 1.
#[test]
fn native_interior_depends_on_plane_translation() {
    for z in [0, 1] {
        let coordinates = [0, 0, z, 1, 0, z, 0, 1, z, 2, 2, z];
        let [a, b, c, d] = points4(coordinates);
        assert_eq!(
            classify_point_triangle3(&a, &b, &c, &d, POLICY)
                .value()
                .unwrap(),
            Triangle3Location::Outside
        );
        assert_eq!(triangles::coplanar(coordinates), Ok(true));
        assert_eq!(triangles::on_edge(coordinates), Ok(false));
        assert_eq!(triangles::reports_containment(coordinates), Ok(z == 1));
        assert_eq!(triangles::reports_interior(coordinates), Ok(z == 1));
    }
}

/// The line and segment meet z = 0 at (−3,9,0) outside the finite
/// diagonal. A native orientation zero also accepts the extension.
#[test]
fn native_triangle_probes_accept_the_edge_extension() {
    let [a, b, c] = [p(0, 0, 0), p(6, 0, 0), p(0, 6, 0)];
    let d = p(-3, 9, -1);
    let e = p(-3, 9, 1);
    assert_eq!(
        classify_segment_triangle3_intersection(&d, &e, &a, &b, &c, POLICY)
            .value()
            .unwrap(),
        SegmentTriangleIntersection::Disjoint
    );
    let point = [0, 0, 0, 6, 0, 0, 0, 6, 0, -3, 9, 0];
    let probe = [0, 0, 0, 6, 0, 0, 0, 6, 0, -3, 9, -1, -3, 9, 1];
    assert_eq!(triangles::reports_containment(point), Ok(true));
    assert_eq!(triangles::on_edge(point), Ok(false));
    assert_eq!(triangles::reports_line_hit(probe), Ok(true));
    assert_eq!(triangles::reports_segment_hit(probe), Ok(true));
}

/// CORE treats the integer dimension −1 as true. One witness lies
/// beyond x = 6 and the other is separated by parallel support planes.
#[test]
fn native_disjoint_dimensions_are_truthy() {
    assert_eq!(
        triangles::reports_segment_hit([0, 0, 0, 6, 0, 0, 0, 6, 0, 8, 8, 0, 9, 8, 0]),
        Ok(true)
    );
    assert_eq!(
        triangles::reports_triangle_hit([
            0, 0, 0, 6, 0, 0, 0, 6, 0, 10, 10, 3, 16, 10, 3, 10, 16, 3
        ]),
        Ok(true)
    );
}

/// With D at the origin and C on the positive Z axis, the determinant
/// reduces to a planar minor of −1. Swapping A and B reverses its sign.
#[test]
fn translated_spatial_determinant_retains_unit_after_cancellation() {
    let m = i64::MAX;
    for (a, b, expected) in [
        ([m, m - 1], [m - 1, m - 2], -1),
        ([m - 1, m - 2], [m, m - 1], 1),
        ([m, m - 1], [m, m - 1], 0),
    ] {
        let coordinates = [a[0], a[1], 0, b[0], b[1], 0, 0, 0, 1, 0, 0, 0];
        assert_eq!(orientation3(coordinates), Ok(expected));
        assert_eq!(
            determinant3_projection(coordinates),
            Ok(f64::from(expected))
        );
    }
}
