//! Exercise strict physical shape queries and the coordinates retained in their reports.

use hyperphysics::{
    AxisAlignedBox3, BoxPointClassification, PhysicsError, PhysicsShape3, Plane3,
    PlanePointClassification, Ray3, RayPlaneClassification, Real, Segment3,
    SegmentPlaneClassification, Triangle3, TrianglePointClassification, Vector3,
};
use proptest::prelude::*;

/// Lift fixture integers into exact scalar arithmetic.
fn r(value: i32) -> Real {
    value.into()
}

/// Build an exact displacement or position from lattice coordinates.
fn v(x: i32, y: i32, z: i32) -> Vector3 {
    Vector3::new([r(x), r(y), r(z)])
}

/// Copy coordinates into the kernel used by the triangle comparison fixture.
fn p(vector: &Vector3) -> hyperlimit::Point3 {
    hyperlimit::Point3::new(vector[0].clone(), vector[1].clone(), vector[2].clone())
}

/// Exercise strict interior, boundary and exterior against inclusive box bounds.
#[test]
fn exact_box_classifies_inside_boundary_and_outside_points() {
    let aabb = AxisAlignedBox3::new(v(0, 0, 0), v(10, 10, 10)).unwrap();

    assert_eq!(
        aabb.classify_point(&v(5, 5, 5)).unwrap(),
        BoxPointClassification::Inside
    );
    assert_eq!(
        aabb.classify_point(&v(0, 5, 5)).unwrap(),
        BoxPointClassification::Boundary
    );
    assert_eq!(
        aabb.classify_point(&v(11, 5, 5)).unwrap(),
        BoxPointClassification::Outside
    );
}

/// Touching boxes share material on a boundary. A positive gap separates them.
#[test]
fn exact_box_disjoint_rejects_only_strict_separation() {
    let left = AxisAlignedBox3::new(v(0, 0, 0), v(1, 1, 1)).unwrap();
    let touching = AxisAlignedBox3::new(v(1, 0, 0), v(2, 1, 1)).unwrap();
    let separated = AxisAlignedBox3::new(v(2, 0, 0), v(3, 1, 1)).unwrap();

    assert!(!left.certified_disjoint(&touching).unwrap());
    assert!(left.certified_disjoint(&separated).unwrap());
}

/// Check the maximizing corner and the minimum-corner tie convention for zero direction.
#[test]
fn support_map_selects_extreme_corner_and_reports_zero_direction() {
    let aabb = AxisAlignedBox3::new(v(-1, -2, -3), v(4, 5, 6)).unwrap();
    let support = aabb.support_map(v(1, -1, 0)).unwrap();
    assert_eq!(support.support_point, Vector3::new([r(4), r(-2), r(-3)]));
    assert!(!support.zero_direction);

    let zero = aabb.support_map(v(0, 0, 0)).unwrap();
    assert_eq!(zero.support_point, Vector3::new([r(-1), r(-2), r(-3)]));
    assert!(zero.zero_direction);
}

/// Check the box family capabilities and a proved reversal of one bound.
#[test]
fn shape_classification_preserves_box_facts_and_rejects_invalid_bounds() {
    assert_eq!(
        AxisAlignedBox3::new(v(2, 0, 0), v(1, 1, 1)).unwrap_err(),
        PhysicsError::InvalidAxisAlignedBox
    );
    let shape =
        PhysicsShape3::axis_aligned_box(AxisAlignedBox3::new(v(0, 0, 0), v(1, 1, 1)).unwrap());
    let report = shape.classification_report();
    assert_eq!(report.family, "axis-aligned-box");
    assert!(report.convex);
    assert!(report.axis_aligned);
    assert!(report.exact_support_map);
}

/// Exercise plane-side signs, ray orientation and endpoint-side combinations.
#[test]
fn plane_classifies_points_rays_and_segments_exactly() {
    let plane = Plane3::new(v(0, 0, 0), v(0, 0, 1));

    assert_eq!(
        plane.classify_point(&v(0, 0, 5)).unwrap().classification,
        PlanePointClassification::Positive
    );
    assert_eq!(
        plane
            .classify_ray(&Ray3::new(v(0, 0, 5), v(0, 0, -1)))
            .unwrap()
            .classification,
        RayPlaneClassification::ForwardIntersection
    );
    assert_eq!(
        plane
            .classify_ray(&Ray3::new(v(0, 0, 5), v(1, 0, 0)))
            .unwrap()
            .classification,
        RayPlaneClassification::Parallel
    );
    assert_eq!(
        plane
            .classify_segment(&Segment3::new(v(0, 0, 5), v(0, 0, -5)))
            .unwrap()
            .classification,
        SegmentPlaneClassification::Crosses
    );
    assert_eq!(
        plane
            .classify_segment(&Segment3::new(v(0, 0, 5), v(1, 0, 5)))
            .unwrap()
            .classification,
        SegmentPlaneClassification::PositiveSide
    );
}

/// Distinguish plane and edge incidence, including a collinear triangle.
#[test]
fn triangle_classifies_coplanar_boundary_outside_and_off_plane_points() {
    let triangle = Triangle3::new([v(0, 0, 0), v(10, 0, 0), v(0, 10, 0)]);

    assert_eq!(
        triangle.classify_point(&v(2, 3, 0)).unwrap().classification,
        TrianglePointClassification::Inside
    );
    assert_eq!(
        triangle.classify_point(&v(5, 0, 0)).unwrap().classification,
        TrianglePointClassification::Boundary
    );
    assert_eq!(
        triangle.classify_point(&v(8, 8, 0)).unwrap().classification,
        TrianglePointClassification::Outside
    );
    assert_eq!(
        triangle.classify_point(&v(2, 3, 1)).unwrap().classification,
        TrianglePointClassification::OffPlane
    );

    let degenerate = Triangle3::new([v(0, 0, 0), v(1, 1, 1), v(2, 2, 2)]);
    assert_eq!(
        degenerate
            .classify_point(&v(0, 0, 0))
            .unwrap()
            .classification,
        TrianglePointClassification::DegenerateTriangle
    );
}

proptest! {
    /// Include endpoints when checking generated lattice points against the closed box.
    #[test]
    fn generated_points_inside_unit_box_are_not_outside(x in 0_i32..=10, y in 0_i32..=10, z in 0_i32..=10) {
        let aabb = AxisAlignedBox3::new(v(0, 0, 0), v(10, 10, 10)).unwrap();
        let class = aabb.classify_point(&v(x, y, z)).unwrap();
        prop_assert_ne!(class, BoxPointClassification::Outside);
    }

    /// A downward unit ray meets the horizontal plane at its starting height.
    #[test]
    fn generated_vertical_ray_intersections_have_expected_parameter(height in 1_i32..1000) {
        let plane = Plane3::new(v(0, 0, 0), v(0, 0, 1));
        let ray = Ray3::new(v(0, 0, height), v(0, 0, -1));

        let report = plane.classify_ray(&ray).unwrap();

        prop_assert_eq!(report.classification, RayPlaneClassification::ForwardIntersection);
        prop_assert_eq!(report.parameter, Some(r(height)));
    }

    /// Use the integer half-space x + y ≤ 10 to identify points in the reference triangle.
    #[test]
    fn generated_lattice_points_inside_reference_triangle_are_not_outside(x in 0_i32..=10, y in 0_i32..=10) {
        let triangle = Triangle3::new([v(0, 0, 0), v(10, 0, 0), v(0, 10, 0)]);
        let report = triangle.classify_point(&v(x, y, 0)).unwrap();

        if x + y <= 10 {
            prop_assert_ne!(report.classification, TrianglePointClassification::Outside);
            prop_assert_ne!(report.classification, TrianglePointClassification::OffPlane);
        }
    }

    /// Compare each physics classification with the strict kernel on the same integer vertices.
    #[test]
    fn generated_triangle_reports_match_hyperlimit_classification(
        coordinates in prop::collection::vec(-3_i32..=3, 12),
    ) {
        let a = v(coordinates[0], coordinates[1], coordinates[2]);
        let b = v(coordinates[3], coordinates[4], coordinates[5]);
        let c = v(coordinates[6], coordinates[7], coordinates[8]);
        let point = v(coordinates[9], coordinates[10], coordinates[11]);
        let report = Triangle3::new([a.clone(), b.clone(), c.clone()])
            .classify_point(&point)
            .unwrap();
        let reference = hyperlimit::classify_point_triangle3(
            &p(&a),
            &p(&b),
            &p(&c),
            &p(&point),
            hyperlimit::PredicatePolicy::STRICT,
        )
        .value()
        .unwrap();
        let reference = match reference {
            hyperlimit::Triangle3Location::Degenerate => {
                TrianglePointClassification::DegenerateTriangle
            }
            hyperlimit::Triangle3Location::OffPlane => TrianglePointClassification::OffPlane,
            hyperlimit::Triangle3Location::Outside => TrianglePointClassification::Outside,
            hyperlimit::Triangle3Location::Inside => TrianglePointClassification::Inside,
            hyperlimit::Triangle3Location::OnEdge | hyperlimit::Triangle3Location::OnVertex => {
                TrianglePointClassification::Boundary
            }
        };

        prop_assert_eq!(report.classification, reference);
    }
}

/// All public plane queries must reject a zero normal and ray queries must reject a zero direction.
#[test]
fn shape_queries_reject_zero_defining_vectors() {
    let mut plane = Plane3::new(v(0, 0, 2), v(0, 0, 1));
    let ray = Ray3::new(v(0, 0, 3), v(0, 0, 0));
    assert_eq!(
        plane.classify_ray(&ray).unwrap_err(),
        PhysicsError::ZeroRayDirection
    );
    plane.normal = v(0, 0, 0);
    let point = v(1, 0, 0);
    assert_eq!(
        plane.classify_point(&point).unwrap_err(),
        PhysicsError::ZeroPlaneNormal
    );
    assert_eq!(
        plane
            .classify_segment(&Segment3::new(point.clone(), point.clone()))
            .unwrap_err(),
        PhysicsError::ZeroPlaneNormal
    );
    assert_eq!(
        plane
            .classify_ray(&Ray3::new(point, v(1, 0, 0)))
            .unwrap_err(),
        PhysicsError::ZeroPlaneNormal
    );
}

/// Reversing and scaling the normal preserves the intersection. Reversing the
/// ray direction changes the sign of its parameter.
#[test]
fn ray_intersection_parameter_uses_supplied_vector_scales() {
    for normal in [v(0, 0, 3), v(0, 0, -2)] {
        let plane = Plane3::new(v(1, 1, 1), normal);
        for (dz, expected, classification) in [
            (-2, 3, RayPlaneClassification::ForwardIntersection),
            (2, -3, RayPlaneClassification::BehindOrigin),
        ] {
            let ray = Ray3::new(v(0, 0, 7), v(1, 0, dz));
            let report = plane.classify_ray(&ray).unwrap();
            assert_eq!(report.classification, classification);
            assert_eq!(report.parameter, Some(r(expected)));
        }
    }
}

/// At the authored plane point the translated numerator is exactly zero. Moving
/// by one along x gives the signed x component of the unnormalized normal.
#[test]
fn translated_plane_reuses_endpoint_incidence_in_either_segment_order() {
    let anchor = Vector3::new([Real::one().sin(), Real::e().cos(), Real::pi()]);
    let normal = Vector3::new([r(3), Real::one().cos(), Real::e().sin()]);
    let plane = Plane3::new(anchor.clone(), normal);
    let above = &anchor + &v(1, 0, 0);
    let point = plane.classify_point(&anchor).unwrap();
    assert_eq!(point.classification, PlanePointClassification::OnPlane);
    assert_eq!(point.signed_distance, Real::zero());
    // The y and z terms cancel exactly. Keep the x displacement in its
    // source representation so equality does not assume rational normalization.
    let step = (&above[0] - &anchor[0]) * r(3);
    assert_eq!(
        hyperlimit::compare_reals(&step, &Real::zero(), hyperlimit::PredicatePolicy::STRICT)
            .value(),
        Some(core::cmp::Ordering::Greater)
    );
    for (start, end, classification, numerators) in [
        (
            &anchor,
            &above,
            SegmentPlaneClassification::StartOnPlane,
            [Real::zero(), step.clone()],
        ),
        (
            &above,
            &anchor,
            SegmentPlaneClassification::EndOnPlane,
            [step, Real::zero()],
        ),
        (
            &anchor,
            &anchor,
            SegmentPlaneClassification::Coplanar,
            [Real::zero(), Real::zero()],
        ),
    ] {
        let report = plane
            .classify_segment(&Segment3::new(start.clone(), end.clone()))
            .unwrap();
        assert_eq!(report.classification, classification);
        assert_eq!(
            [report.start_signed_distance, report.end_signed_distance],
            numerators
        );
    }
}
