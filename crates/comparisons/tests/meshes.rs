//! Strict Hypermesh triangle and plane comparisons against integer geometry
//! and the exactCorelib C++ adapter. Ignored cases retain known oracle differences.

use exactcore_hyper_comparison::{spatial, triangles};
use hyperlattice::HomogeneousPoint3;
use hypermesh::{
    Classification, ConvexPolygon, MeshCertainty, MeshContext, PairwiseIntersection, Plane, Point3,
    PredicatePolicy, Real, convex_triangle, intersect_polygons,
};
use proptest::prelude::*;
use std::cmp::Ordering;

/// Require certified decisions on the integer comparison domain.
const CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::STRICT);

/// Embed a signed fixture integer exactly.
fn r(value: i64) -> Real {
    value.into()
}

/// Build Cartesian coordinates for the Hypermesh side of a comparison.
fn p(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Lift the affine query into the unit-weight chart.
fn homogeneous(point: &Point3) -> HomogeneousPoint3 {
    HomogeneousPoint3::new(
        point.x.clone(),
        point.y.clone(),
        point.z.clone(),
        Real::one(),
    )
}

/// Construct a triangular face and require a certified receipt.
fn triangle(a: Point3, b: Point3, c: Point3, polygon_index: isize) -> ConvexPolygon {
    let outcome = convex_triangle(&CONTEXT, &a, &b, &c, 0, polygon_index).unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    outcome.into_value()
}

/// Flatten two xyz triples of vertices into the adapter’s two-triangle argument.
fn core_triangle_coordinates(first: [[i64; 3]; 3], second: [[i64; 3]; 3]) -> [i64; 18] {
    [
        first[0][0],
        first[0][1],
        first[0][2],
        first[1][0],
        first[1][1],
        first[1][2],
        first[2][0],
        first[2][1],
        first[2][2],
        second[0][0],
        second[0][1],
        second[0][2],
        second[1][0],
        second[1][1],
        second[1][2],
        second[2][0],
        second[2][1],
        second[2][2],
    ]
}

/// Map the three decided classifications to the adapter’s signed convention.
fn classification_sign(classification: Classification) -> i32 {
    match classification {
        Classification::Negative => -1,
        Classification::On => 0,
        Classification::Positive => 1,
    }
}

#[test]
/// Check two off-plane points and three defining points against the C++ side and incidence predicates.
fn plane_construction_expression_and_classification_match() {
    let a = p(1, -2, 3);
    let b = p(7, 1, 4);
    let c = p(-3, 6, 2);
    let plane = Plane::from_points(&a, &b, &c);
    assert!(plane.is_valid(&CONTEXT).unwrap().into_value());

    for [x, y, z] in [[1, -2, 3], [7, 1, 4], [-3, 6, 2], [2, 3, 11], [-5, 0, -7]] {
        let query = p(x, y, z);
        let coordinates = [1, -2, 3, 7, 1, 4, -3, 6, 2, x, y, z];
        let classification = hypermesh::classify_point(&CONTEXT, &query, &plane)
            .unwrap()
            .into_value();
        assert_eq!(
            spatial::plane3_side(coordinates).unwrap(),
            classification_sign(classification)
        );
        assert_eq!(
            spatial::plane3_contains_point(coordinates).unwrap(),
            classification == Classification::On
        );
        let expression_sign = match plane
            .expression_at_point(&query)
            .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
            .ordering()
            .unwrap()
        {
            Ordering::Less => -1,
            Ordering::Equal => 0,
            Ordering::Greater => 1,
        };
        assert_eq!(expression_sign, classification_sign(classification));
    }
}

#[test]
/// Reversing the defining triple in C++ and the oriented Hypermesh normal reverses the side.
fn inverted_plane_matches_reversed_core_support_orientation() {
    let a = p(0, 0, 0);
    let b = p(6, 0, 0);
    let c = p(0, 6, 0);
    let query = p(1, 1, 5);
    let plane = Plane::from_points(&a, &b, &c);
    let forward = hypermesh::classify_point(&CONTEXT, &query, &plane)
        .unwrap()
        .into_value();
    let reverse = hypermesh::classify_point(&CONTEXT, &query, &plane.inverted())
        .unwrap()
        .into_value();
    assert_eq!(classification_sign(reverse), -classification_sign(forward));

    let forward_coordinates = [0, 0, 0, 6, 0, 0, 0, 6, 0, 1, 1, 5];
    let reverse_coordinates = [0, 0, 0, 0, 6, 0, 6, 0, 0, 1, 1, 5];
    assert_eq!(
        spatial::plane3_side(reverse_coordinates).unwrap(),
        -spatial::plane3_side(forward_coordinates).unwrap()
    );
}

#[test]
/// Compare triangle vertices, support incidence, boundary and relative interior on six fixed
/// queries, including both sides of the support plane.
fn convex_triangle_structure_and_point_topology_match() {
    let polygon = triangle(p(0, 0, 0), p(6, 0, 0), p(0, 6, 0), 0);
    assert_eq!(polygon.vertex_count(), 3);
    assert!(polygon.is_valid(&CONTEXT).unwrap().into_value());
    assert_eq!(
        polygon.vertices(&CONTEXT).unwrap().into_value(),
        vec![p(0, 0, 0), p(6, 0, 0), p(0, 6, 0),]
    );

    let cases = [
        ([1, 1, 0], true, true, false),
        ([3, 0, 0], true, false, true),
        ([0, 0, 0], true, false, true),
        ([5, 5, 0], false, false, false),
        ([1, 1, 2], false, false, false),
        ([1, 1, -2], false, false, false),
    ];
    for ([x, y, z], expected_contains, expected_inside, expected_edge) in cases {
        let query = p(x, y, z);
        let projective = homogeneous(&query);
        assert_eq!(
            polygon
                .contains_point(&CONTEXT, &projective)
                .unwrap()
                .into_value(),
            expected_contains
        );
        assert_eq!(
            polygon
                .contains_point_strictly(&CONTEXT, &projective)
                .unwrap()
                .into_value(),
            expected_inside
        );
        let coordinates = [0, 0, 0, 6, 0, 0, 0, 6, 0, x, y, z];
        assert_eq!(triangles::coplanar(coordinates).unwrap(), z == 0);
        if z == 0 {
            assert_eq!(
                triangles::reports_containment(coordinates).unwrap(),
                expected_contains,
                "CORE contains at ({x}, {y}, {z})"
            );
            assert_eq!(
                triangles::on_edge(coordinates).unwrap(),
                expected_edge,
                "CORE edge at ({x}, {y}, {z})"
            );
            assert_eq!(
                triangles::reports_interior(coordinates).unwrap(),
                expected_inside,
                "CORE inside at ({x}, {y}, {z})"
            );
        }
    }
}

#[test]
/// Check four affine queries on both traversals and a strict sign on opposite normals.
fn convex_triangle_inversion_preserves_closed_set_and_reverses_support() {
    let polygon = triangle(p(0, 0, 0), p(6, 0, 0), p(0, 6, 0), 0);
    let inverted = polygon.inverted();
    for query in [p(1, 1, 0), p(3, 0, 0), p(5, 5, 0), p(1, 1, 2)] {
        let projective = homogeneous(&query);
        assert_eq!(
            polygon
                .contains_point(&CONTEXT, &projective)
                .unwrap()
                .into_value(),
            inverted
                .contains_point(&CONTEXT, &projective)
                .unwrap()
                .into_value()
        );
    }
    let above = p(1, 1, 2);
    let forward = hypermesh::classify_point(&CONTEXT, &above, polygon.support_plane())
        .unwrap()
        .into_value();
    let reverse = hypermesh::classify_point(&CONTEXT, &above, inverted.support_plane())
        .unwrap()
        .into_value();
    assert_eq!(classification_sign(reverse), -classification_sign(forward));
}

#[test]
/// Check both exact segment endpoints and the coarser native contact flag.
fn pairwise_triangle_intersection_topology_matches_for_contacts() {
    let base_points = [[0, 0, 0], [6, 0, 0], [0, 6, 0]];
    let base = triangle(p(0, 0, 0), p(6, 0, 0), p(0, 6, 0), 0);
    // CORE's coplanar clipping path returns pointers owned by temporary
    // Polygon3d values and can segfault. Keep the live differential call on
    // the non-coplanar path; the unsafe coplanar cases are recorded in the
    // coverage manifest instead of being invoked by a test process.
    let cases = [([[1, 1, -2], [1, 1, 2], [4, 1, 0]], "non-coplanar segment")];

    for (other_points, context) in cases {
        let other = triangle(
            p(other_points[0][0], other_points[0][1], other_points[0][2]),
            p(other_points[1][0], other_points[1][1], other_points[1][2]),
            p(other_points[2][0], other_points[2][1], other_points[2][2]),
            1,
        );
        let relation = intersect_polygons(&CONTEXT, &base, &other, 1).unwrap();
        assert_eq!(relation.certainty, MeshCertainty::Certified);
        let PairwiseIntersection::NonCoplanarSegment(segment) = relation.value else {
            panic!("{context}: expected a segment, got {:?}", relation.value);
        };
        assert_eq!(segment.other_polygon_idx, 1);
        let (a, b) = (p(1, 1, 0), p(4, 1, 0));
        assert!((segment.v0 == a && segment.v1 == b) || (segment.v0 == b && segment.v1 == a));
        assert!(
            triangles::reports_triangle_hit(core_triangle_coordinates(base_points, other_points))
                .unwrap(),
            "{context}"
        );
    }
}

/// Replay the minimized exterior point from `meshes.proptest-regressions`.
/// It lies on x + y = 6 but x is negative. Only the finite edge and its
/// endpoints belong to the closed triangle, regardless of projective scale.
#[test]
fn supporting_line_does_not_extend_the_triangle() {
    let polygon = triangle(p(0, 0, 0), p(6, 0, 0), p(0, 6, 0), 0);
    for (x, y, expected) in [
        (-3, 9, false),
        (0, 6, true),
        (3, 3, true),
        (6, 0, true),
        (9, -3, false),
    ] {
        for w in [1, -3] {
            let query = HomogeneousPoint3::new(r(w * x), r(w * y), r(0), r(w));
            let closed = polygon.contains_point(&CONTEXT, &query).unwrap();
            let interior = polygon.contains_point_strictly(&CONTEXT, &query).unwrap();
            assert_eq!(closed.certainty, MeshCertainty::Certified);
            assert_eq!(interior.certainty, MeshCertainty::Certified);
            assert_eq!(closed.value, expected, "({x}, {y}) at weight {w}");
            assert!(!interior.value);
        }
    }
}

/// The first triangle lies in x ≤ 6 and the second in x ≥ 10. Neither
/// operand order needs the external coplanar clipping routine.
#[test]
fn coplanar_triangles_with_a_separating_axis_are_disjoint() {
    let pair = core_triangle_coordinates(
        [[0, 0, 0], [6, 0, 0], [0, 6, 0]],
        [[10, 10, 0], [14, 10, 0], [10, 14, 0]],
    );
    assert_eq!(
        triangles::reports_triangle_hit(pair).unwrap_err().status,
        -9
    );
    let a = triangle(p(0, 0, 0), p(6, 0, 0), p(0, 6, 0), 0);
    let b = triangle(p(10, 10, 0), p(14, 10, 0), p(10, 14, 0), 1);
    for (left, right, index) in [(&a, &b, 1), (&b, &a, 0)] {
        let result = intersect_polygons(&CONTEXT, left, right, index).unwrap();
        assert_eq!(result.certainty, MeshCertainty::Certified);
        assert!(matches!(result.value, PairwiseIntersection::Disjoint));
    }
}

proptest! {
    #![proptest_config(ProptestConfig {
        failure_persistence: Some(Box::new(proptest::test_runner::FileFailurePersistence::WithSource(
            "proptest-regressions",
        ))),
        ..ProptestConfig::with_cases(192)
    })]

    #[test]
    /// Compare closed and strict membership with integer half-spaces at positive and negative scales.
    fn integer_triangle_point_classification_matches(x in -4_i64..=10, y in -4_i64..=10, z in -2_i64..=2) {
        let polygon = triangle(p(0, 0, 0), p(6, 0, 0), p(0, 6, 0), 0);
        let query = p(x, y, z);
        let projective = homogeneous(&query);
        let hyper_contains = polygon.contains_point(&CONTEXT, &projective).unwrap().into_value();
        let hyper_inside = polygon.contains_point_strictly(&CONTEXT, &projective).unwrap().into_value();
        let closed = z == 0 && x >= 0 && y >= 0 && x + y <= 6;
        let interior = z == 0 && x > 0 && y > 0 && x + y < 6;
        prop_assert_eq!(hyper_contains, closed);
        prop_assert_eq!(hyper_inside, interior);
        let negative = HomogeneousPoint3::new(r(-3*x),r(-3*y),r(-3*z),r(-3));
        prop_assert_eq!(polygon.contains_point(&CONTEXT,&negative).unwrap().value, closed);
        prop_assert_eq!(polygon.contains_point_strictly(&CONTEXT,&negative).unwrap().value, interior);
        let coordinates = [0, 0, 0, 6, 0, 0, 0, 6, 0, x, y, z];
        prop_assert_eq!(triangles::coplanar(coordinates).unwrap(), z == 0);
        if z == 0 {
            // CORE treats any point on an edge's infinite supporting line as
            // contained, even beyond the finite edge endpoints.
            if hyper_contains || (x != 0 && y != 0 && x + y != 6) {
                prop_assert_eq!(triangles::reports_containment(coordinates).unwrap(), hyper_contains);
            }
            prop_assert_eq!(triangles::reports_interior(coordinates).unwrap(), hyper_inside);
        }
    }
}

#[test]
#[ignore = "CORE T5: Triangle3d::contains accepts off-plane points"]
/// Retain the off-plane counterexample to the external oracle’s membership rule.
fn off_plane_triangle_point_containment_matches() {
    let polygon = triangle(p(0, 0, 0), p(6, 0, 0), p(0, 6, 0), 0);
    let query = p(1, 1, 2);
    assert!(
        !polygon
            .contains_point(&CONTEXT, &homogeneous(&query))
            .unwrap()
            .into_value()
    );
    assert!(!triangles::reports_containment([0, 0, 0, 6, 0, 0, 0, 6, 0, 1, 1, 2]).unwrap());
}

#[test]
#[ignore = "known exactCorelib Triangle3d::contains accepts extensions of finite edges"]
/// Retain an exterior point on the infinite extension of an actual edge.
fn outside_point_on_edge_support_line_is_not_contained() {
    let polygon = triangle(p(0, 0, 0), p(6, 0, 0), p(0, 6, 0), 0);
    let query = p(-3, 9, 0);
    assert!(
        !polygon
            .contains_point(&CONTEXT, &homogeneous(&query))
            .unwrap()
            .into_value()
    );
    assert!(!triangles::reports_containment([0, 0, 0, 6, 0, 0, 0, 6, 0, -3, 9, 0]).unwrap());
}

#[test]
#[ignore = "known exactCorelib Triangle3d do_intersect converts disjoint dimension -1 to true"]
/// Preserve the original geometric expectation. The adapter now refuses
/// this unsafe coplanar path before entering the native clipper.
fn disjoint_triangle_boolean_intersection_matches() {
    let base_points = [[0, 0, 0], [6, 0, 0], [0, 6, 0]];
    let other_points = [[10, 10, 0], [14, 10, 0], [10, 14, 0]];
    let base = triangle(p(0, 0, 0), p(6, 0, 0), p(0, 6, 0), 0);
    let other = triangle(p(10, 10, 0), p(14, 10, 0), p(10, 14, 0), 1);
    assert!(matches!(
        intersect_polygons(&CONTEXT, &base, &other, 1)
            .unwrap()
            .into_value(),
        PairwiseIntersection::Disjoint
    ));
    assert!(
        !triangles::reports_triangle_hit(core_triangle_coordinates(base_points, other_points))
            .unwrap()
    );
}
