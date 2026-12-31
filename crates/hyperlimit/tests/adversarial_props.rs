//! Generated integer-domain predicate and construction properties.
//!
//! Proptest requests 256 cases per property. Coordinates are bounded integers,
//! sometimes carried through exactly representable `f64`, rather than arbitrary
//! floating inputs. Each generated predicate must decide with a
//! certified receipt under APPROXIMATE_512. The batch comparison additionally
//! checks that scalar and batch calls return identical stages and certainty.
//! Transverse segment and ray reports and the fixed coplanar controls also run under STRICT.

use hyperlimit::{
    BallIntersection, CircleLineRelation, CircleSegmentRelation, ConvexPointLocation, Plane3,
    PlaneSide, Point2, Point3, Sign, classify_ball3_intersection, classify_circle_line2,
    classify_circle_segment2, classify_homogeneous_point_plane, classify_point_convex_planes3,
    classify_point_convex_polygon2, classify_point_line, classify_point_plane,
    classify_ray_triangle3_intersection, classify_segment_triangle3_intersection,
    classify_segment3_intersection, compare_point_aabb3_distance_squared,
    compare_point_line3_distance_squared, compare_point_plane_distance_squared,
    compare_point_segment2_distance_squared, compare_point_segment3_distance_squared,
    compare_point_triangle3_distance_squared, incircle2, intersect_three_planes,
    intersect_two_planes, orient2, orient2_batch, orient3,
};
use proptest::prelude::*;
#[path = "support/certified.rs"]
mod receipt;
use receipt::certified;

/// Policy used by these fixtures; permits an approximate terminal without requiring it.
const APPROX: hyperlimit::PredicatePolicy = hyperlimit::PredicatePolicy::APPROXIMATE_512;

/// Exact scalar carrier used to retain imported binary values and constructed expressions.
type Real = hyperreal::Real;

/// Import the exact binary value of a finite `f64`; panic for NaN or infinity.
fn real(value: f64) -> Real {
    Real::try_from(value).expect("finite generated scalar")
}

/// Build a planar point from exact binary imports; panic on any nonfinite coordinate.
fn p2(x: f64, y: f64) -> Point2 {
    Point2::new(real(x), real(y))
}

/// Build a spatial point from exact binary imports; panic on any nonfinite coordinate.
fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(real(x), real(y), real(z))
}

/// Build a planar point by exact integer conversion of both coordinates.
fn p2i(x: i32, y: i32) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Translate planar coordinates by exact integer offsets.
fn translate2i(point: &Point2, dx: i32, dy: i32) -> Point2 {
    let dx = Real::from(dx);
    let dy = Real::from(dy);
    Point2::new(&point.x + &dx, &point.y + &dy)
}

/// Scale planar coordinates by an exact integer; the helper imposes no positivity check.
fn scale2i(point: &Point2, scale: i32) -> Point2 {
    let scale = Real::from(scale);
    Point2::new(&point.x * &scale, &point.y * &scale)
}

/// Negate the x coordinate, reflecting across the y axis and reversing orientation.
fn reflect_x(point: &Point2) -> Point2 {
    Point2::new(-&point.x, point.y.clone())
}

/// Generate integer-valued f64 coordinates in the inclusive range `[-10000, 10000]`.
fn small_coord() -> impl Strategy<Value = f64> {
    (-10_000_i32..=10_000).prop_map(|value| value as f64)
}

/// Generate two independent bounded integer coordinates and import them exactly.
fn point2() -> impl Strategy<Value = Point2> {
    (small_coord(), small_coord()).prop_map(|(x, y)| p2(x, y))
}

/// Generate three independent bounded integer coordinates and import them exactly.
fn point3() -> impl Strategy<Value = Point3> {
    (small_coord(), small_coord(), small_coord()).prop_map(|(x, y, z)| p3(x, y, z))
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    /// Require cyclic signs to agree and swapping vertices to reverse the sign.
    #[test]
    fn orient2d_is_cyclic_and_reverses_on_swap(a in point2(), b in point2(), c in point2()) {
        let abc = certified(orient2(&a, &b, &c, APPROX));
        let bca = certified(orient2(&b, &c, &a, APPROX));
        let acb = certified(orient2(&a, &c, &b, APPROX));

        prop_assert_eq!(abc, bca);
        prop_assert_eq!(abc.reversed(), acb);
    }

    /// Require the certified line side corresponding to the orientation sign.
    #[test]
    fn classify_point_line_matches_orient2d_sign(a in point2(), b in point2(), c in point2()) {
        let orient = certified(orient2(&a, &b, &c, APPROX));
        let side = certified(classify_point_line(&a, &b, &c, APPROX));

        prop_assert_eq!(side, orient.into());
    }

    /// Compare complete batch/scalar outcomes for generated lists of zero through 63 triples.
    #[test]
    fn orient2d_batch_matches_scalar_for_generated_cases(cases in prop::collection::vec((point2(), point2(), point2()), 0..64)) {
        let batch = orient2_batch(&cases, APPROX);
        for &outcome in &batch {
            certified(outcome);
        }
        prop_assert_eq!(
            batch,
            cases
                .iter()
                .map(|(a, b, c)| orient2(a, b, c, APPROX))
                .collect::<Vec<_>>()
        );
    }

    /// Require reversed signs after swapping two vertices.
    #[test]
    fn orient3d_reverses_when_two_vertices_swap(a in point3(), b in point3(), c in point3(), d in point3()) {
        let abcd = certified(orient3(&a, &b, &c, &d, APPROX));
        let bacd = certified(orient3(&b, &a, &c, &d, APPROX));

        prop_assert_eq!(abcd.reversed(), bacd);
    }

    /// Require a decided z-plane side matching comparison of exact small integer coordinates.
    #[test]
    fn axis_aligned_plane_classification_matches_coordinate_difference(x in small_coord(), y in small_coord(), z in small_coord(), plane_z in small_coord()) {
        let point = p3(x, y, z);
        let plane = Plane3::new(p3(0.0, 0.0, 1.0), real(-plane_z));
        let expected = if z > plane_z {
            PlaneSide::Above
        } else if z < plane_z {
            PlaneSide::Below
        } else {
            PlaneSide::On
        };

        prop_assert_eq!(certified(classify_point_plane(&point, &plane, APPROX)), expected);
    }

    /// Require a zero orientation for integer points `a`, `a+d`, `a+t*d`.
    ///
    /// The direction may vanish and t may extrapolate beyond the segment.
    #[test]
    fn generated_collinear_points_classify_as_zero_on_oriented_line(x0 in -1000_i32..=1000, y0 in -1000_i32..=1000, dx in -100_i32..=100, dy in -100_i32..=100, t in -100_i32..=100) {
        let a = p2(x0 as f64, y0 as f64);
        let b = p2((x0 + dx) as f64, (y0 + dy) as f64);
        let c = p2((x0 + t * dx) as f64, (y0 + t * dy) as f64);

        prop_assert_eq!(certified(orient2(&a, &b, &c, APPROX)), Sign::Zero);
    }

    /// Require a zero orientation for the xy basis and a generated point at z = 0.
    #[test]
    fn generated_coplanar_axis_points_classify_as_zero_on_plane(x in small_coord(), y in small_coord()) {
        let a = p3(0.0, 0.0, 0.0);
        let b = p3(1.0, 0.0, 0.0);
        let c = p3(0.0, 1.0, 0.0);
        let d = p3(x, y, 0.0);

        prop_assert_eq!(certified(orient3(&a, &b, &c, &d, APPROX)), Sign::Zero);
    }

    /// Check a coordinate-plane intersection's homogeneous weight, affine value, and incidence.
    ///
    /// Coordinates range inclusively from -1000 to 1000. The weight must equal one;
    /// affine conversion is also exercised before the homogeneous incidence queries.
    /// Intersecting the x/y plane line with the z plane must reproduce the same point.
    #[test]
    fn homogeneous_coordinate_plane_intersections_round_trip_without_scalar_division(
        x in -1000_i32..=1000,
        y in -1000_i32..=1000,
        z in -1000_i32..=1000,
    ) {
        // Three coordinate planes define one homogeneous point. Check its weight
        // and affine conversion, then test homogeneous incidence and agreement
        // with the construction through the x/y intersection line.
        let x_plane = Plane3::new(p3(1.0, 0.0, 0.0), Real::from(-x));
        let y_plane = Plane3::new(p3(0.0, 1.0, 0.0), Real::from(-y));
        let z_plane = Plane3::new(p3(0.0, 0.0, 1.0), Real::from(-z));

        let point = intersect_three_planes(&x_plane, &y_plane, &z_plane);
        prop_assert_eq!(&point.w, &Real::from(1));
        prop_assert_eq!(point.to_affine_point().unwrap(), p3(x as f64, y as f64, z as f64));
        for plane in [&x_plane, &y_plane, &z_plane] {
            prop_assert!(certified(classify_homogeneous_point_plane(&point, plane, APPROX)));
        }

        let line = intersect_two_planes(&x_plane, &y_plane);
        prop_assert_eq!(line.intersect_plane(&z_plane), point);
    }

    /// Require the same certified intersection relation after exchange or endpoint reversal.
    #[test]
    fn segment3_intersection_is_symmetric_for_generated_integer_segments(
        a in point3(),
        b in point3(),
        c in point3(),
        d in point3(),
    ) {
        let relation = certified(classify_segment3_intersection(&a, &b, &c, &d, APPROX));
        prop_assert_eq!(
            relation,
            certified(classify_segment3_intersection(&c, &d, &a, &b, APPROX))
        );
        prop_assert_eq!(
            relation,
            certified(classify_segment3_intersection(&b, &a, &c, &d, APPROX))
        );
    }

    /// Compare certified distance orderings under cyclic and swapped triangle vertices.
    ///
    /// Squared thresholds range inclusively from zero to one million; degenerate
    /// triangles remain in the input domain.
    #[test]
    fn point_triangle3_distance_is_permutation_invariant(
        point in point3(),
        a in point3(),
        b in point3(),
        c in point3(),
        threshold_squared in 0_i32..=1_000_000,
    ) {
        let threshold_squared = Real::from(threshold_squared);
        let relation = certified(compare_point_triangle3_distance_squared(
            &point, &a, &b, &c, &threshold_squared, APPROX,
        ));
        prop_assert_eq!(
            relation,
            certified(compare_point_triangle3_distance_squared(
                &point, &b, &c, &a, &threshold_squared, APPROX,
            ))
        );
        prop_assert_eq!(
            relation,
            certified(compare_point_triangle3_distance_squared(
                &point, &a, &c, &b, &threshold_squared, APPROX,
            ))
        );
    }

    /// Require a decided Equal comparison against zero at the first triangle vertex.
    ///
    /// Generated triangles include repeated and collinear vertices.
    #[test]
    fn point_triangle3_vertices_have_exactly_zero_distance(
        a in point3(),
        b in point3(),
        c in point3(),
    ) {
        prop_assert_eq!(
            certified(compare_point_triangle3_distance_squared(
                &a, &a, &b, &c, &Real::from(0), APPROX,
            )),
            std::cmp::Ordering::Equal
        );
    }

    /// Compare certified distance orderings after endpoint reversal and integer translation.
    ///
    /// Squared thresholds are in `[0, 1000000]`; translation components are in
    /// `[-1000, 1000]`. Each ordering must be certified.
    #[test]
    fn point_segment2_distance_is_symmetric_and_translation_invariant(
        point in point2(),
        a in point2(),
        b in point2(),
        threshold_squared in 0_i32..=1_000_000,
        dx in -1000_i32..=1000,
        dy in -1000_i32..=1000,
    ) {
        let threshold_squared = Real::from(threshold_squared);
        let relation = certified(compare_point_segment2_distance_squared(
            &point, &a, &b, &threshold_squared, APPROX,
        ));
        prop_assert_eq!(
            relation,
            certified(compare_point_segment2_distance_squared(
                &point, &b, &a, &threshold_squared, APPROX,
            ))
        );
        prop_assert_eq!(
            relation,
            certified(compare_point_segment2_distance_squared(
                &translate2i(&point, dx, dy),
                &translate2i(&a, dx, dy),
                &translate2i(&b, dx, dy),
                &threshold_squared,
                APPROX,
            ))
        );
    }

    /// Require zero-distance values at incident points and external contact for coincident point balls.
    ///
    /// Checks cover planar/spatial segments, a spatial line, and a horizontal plane,
    /// plus coincident zero-radius balls and a point box against a zero-radius
    /// sphere. Each classification must be certified.
    #[test]
    fn zero_distance_feature_comparisons_remain_exact_on_incidence(
        a in point3(),
        b in point3(),
    ) {
        let zero = Real::from(0);
        let a2 = Point2::new(a.x.clone(), a.y.clone());
        let b2 = Point2::new(b.x.clone(), b.y.clone());
        prop_assert_eq!(
            certified(compare_point_segment2_distance_squared(&a2, &a2, &b2, &zero, APPROX)),
            std::cmp::Ordering::Equal
        );
        prop_assert_eq!(
            certified(compare_point_line3_distance_squared(&a, &a, &b, &zero, APPROX)),
            std::cmp::Ordering::Equal
        );
        prop_assert_eq!(
            certified(compare_point_segment3_distance_squared(&a, &a, &b, &zero, APPROX)),
            std::cmp::Ordering::Equal
        );

        let plane = Plane3::new(p3(0.0, 0.0, 1.0), -a.z.clone());
        prop_assert_eq!(
            certified(compare_point_plane_distance_squared(&a, &plane, &zero, APPROX)),
            hyperlimit::PlaneDistanceComparison::Distance(std::cmp::Ordering::Equal)
        );
        prop_assert_eq!(
            certified(classify_ball3_intersection(&a, &zero, &a, &zero, APPROX).unwrap()),
            BallIntersection::ExternalContact
        );
        prop_assert_eq!(
            certified(compare_point_aabb3_distance_squared(&a,&a,&a,&zero,APPROX)),
            core::cmp::Ordering::Equal
        );
    }

    /// Classify vertical segments and rays against the triangle's three closed halfplanes.
    ///
    /// Integer probes in `[-5, 45]^2` include its interior, boundary and exterior.
    /// Check transverse contact against closed membership and zero plane distance.
    /// Both cross the plane at (x,y,0) even on misses. Count tight
    /// triangle inequalities to distinguish interior, edge and vertex hits.
    #[test]
    fn generated_vertical_segment_and_ray_match_closed_triangle_membership(
        x in -5_i32..=45,
        y in -5_i32..=45,
    ) {
        let a = p3(0.0, 0.0, 0.0);
        let b = p3(40.0, 0.0, 0.0);
        let c = p3(0.0, 40.0, 0.0);
        let point = p3(x as f64, y as f64, 0.0);
        let below = p3(x as f64, y as f64, -5.0);
        let above = p3(x as f64, y as f64, 5.0);
        let direction = p3(0.0, 0.0, 1.0);
        let intersects = x >= 0 && y >= 0 && x + y <= 40;

        let segment = certified(classify_segment_triangle3_intersection(
            &below, &above, &a, &b, &c, APPROX,
        ));
        let ray = certified(classify_ray_triangle3_intersection(
            &below, &direction, &a, &b, &c, APPROX,
        ));
        // The nonzero z components exclude planar overlap. A hit needs finite containment.
        prop_assert_ne!(segment, hyperlimit::SegmentTriangleIntersection::Coplanar);
        prop_assert_ne!(ray, hyperlimit::RayTriangleIntersection::Coplanar);
        prop_assert_eq!(segment.may_intersect(), intersects);
        prop_assert_eq!(ray.may_intersect(), intersects);
        use hyperlimit::{
            PredicatePolicy, Triangle3Location, classify_ray_triangle3_intersection_report,
            classify_segment_triangle3_intersection_report,
        };
        let location = if intersects {
            match [x, y, 40 - x - y].iter().filter(|&&value| value == 0).count() {
                0 => Triangle3Location::Inside,
                1 => Triangle3Location::OnEdge,
                _ => Triangle3Location::OnVertex,
            }
        } else {
            Triangle3Location::Outside
        };
        for policy in [PredicatePolicy::STRICT, APPROX] {
            let report = certified(classify_segment_triangle3_intersection_report(
                &below, &above, &a, &b, &c, policy,
            )).unwrap();
            prop_assert_eq!(report.relation, segment);
            prop_assert_eq!(report.plane_event.point.as_ref(), Some(&point));
            prop_assert_eq!(report.triangle_location.map(certified), Some(location));
            prop_assert_eq!(certified(report.validate_against_sources(
                &below, &above, &a, &b, &c, policy,
            )), Ok(()));
            let hit = certified(classify_ray_triangle3_intersection_report(
                &below, &direction, &a, &b, &c, policy,
            ));
            prop_assert_eq!(hit.relation, ray);
            prop_assert_eq!(hit.parameter.as_ref(), Some(&Real::from(5)));
            prop_assert_eq!(hit.point.as_ref(), Some(&point));
            prop_assert_eq!(hit.triangle_location.map(certified), Some(location));
            prop_assert_eq!(certified(hit.validate_against_sources(
                &below, &direction, &a, &b, &c, policy,
            )), Ok(()));
        }
        if intersects {
            prop_assert_eq!(
                certified(compare_point_plane_distance_squared(
                    &point,
                    &Plane3::new(p3(0.0, 0.0, 1.0), Real::from(0)),
                    &Real::from(0),
                    APPROX,
                )),
                hyperlimit::PlaneDistanceComparison::Distance(std::cmp::Ordering::Equal)
            );
        }
    }

    /// Require line/segment relations from comparing integer `abs(y)` with radius five.
    ///
    /// The y range is `[-10, 10]`; segment endpoints at x = -10 and 10 cover every
    /// possible intersection with the circle.
    #[test]
    fn generated_horizontal_circle_lines_match_radius_squared(y in -10_i32..=10) {
        let center = p2(0.0, 0.0);
        let radius_squared = Real::from(25);
        let line_relation = if y.abs() < 5 {
            CircleLineRelation::Secant
        } else if y.abs() == 5 {
            CircleLineRelation::Tangent
        } else {
            CircleLineRelation::Disjoint
        };
        let segment_relation = if y.abs() < 5 {
            CircleSegmentRelation::TwoCrossings
        } else if y.abs() == 5 {
            CircleSegmentRelation::InteriorTouch
        } else {
            CircleSegmentRelation::Disjoint
        };

        prop_assert_eq!(
            certified(classify_circle_line2(&center, &radius_squared, &p2(-10.0, y as f64), &p2(10.0, y as f64), APPROX).unwrap()),
            line_relation
        );
        prop_assert_eq!(
            certified(classify_circle_segment2(&center, &radius_squared, &p2(-10.0, y as f64), &p2(10.0, y as f64), APPROX).unwrap()),
            segment_relation
        );
    }

    /// Require square/cube location labels from exact coordinate interval membership.
    ///
    /// Queries range over integer `[-2, 6]^3`; the closed square and cube span
    /// `[0, 4]` on each axis. Polygon winding and six outward plane normals encode
    /// the same inclusive boundaries. Repeating the closing vertex and adding
    /// the constant inequality zero <= zero must preserve both locations.
    #[test]
    fn generated_axis_boxes_match_convex_classifiers(x in -2_i32..=6, y in -2_i32..=6, z in -2_i32..=6) {
        let square = vec![p2(0.0, 0.0), p2(4.0, 0.0), p2(4.0, 4.0), p2(0.0, 4.0)];
        let expected_2d = if (0..=4).contains(&x) && (0..=4).contains(&y) {
            if x == 0 || x == 4 || y == 0 || y == 4 {
                ConvexPointLocation::Boundary
            } else {
                ConvexPointLocation::Inside
            }
        } else {
            ConvexPointLocation::Outside
        };
        prop_assert_eq!(
            certified(classify_point_convex_polygon2(&square, &p2(x as f64, y as f64), APPROX)),
            expected_2d
        );
        let mut closed = square;
        closed.push(closed[0].clone());
        prop_assert_eq!(
            certified(classify_point_convex_polygon2(&closed, &p2(x as f64, y as f64), APPROX)),
            expected_2d
        );

        let mut planes = vec![
            Plane3::new(p3(-1.0, 0.0, 0.0), Real::from(0)),
            Plane3::new(p3(1.0, 0.0, 0.0), Real::from(-4)),
            Plane3::new(p3(0.0, -1.0, 0.0), Real::from(0)),
            Plane3::new(p3(0.0, 1.0, 0.0), Real::from(-4)),
            Plane3::new(p3(0.0, 0.0, -1.0), Real::from(0)),
            Plane3::new(p3(0.0, 0.0, 1.0), Real::from(-4)),
        ];
        let expected_3d = if (0..=4).contains(&x) && (0..=4).contains(&y) && (0..=4).contains(&z) {
            if x == 0 || x == 4 || y == 0 || y == 4 || z == 0 || z == 4 {
                ConvexPointLocation::Boundary
            } else {
                ConvexPointLocation::Inside
            }
        } else {
            ConvexPointLocation::Outside
        };
        prop_assert_eq!(
            certified(classify_point_convex_planes3(&planes, &p3(x as f64, y as f64, z as f64), APPROX)),
            expected_3d
        );
        planes.push(Plane3::new(Point3::origin(), Real::zero()));
        prop_assert_eq!(
            certified(classify_point_convex_planes3(&planes, &p3(x as f64, y as f64, z as f64), APPROX)),
            expected_3d
        );
    }

    /// Check decided incircle signs against `x*x+y*y` for integer queries in `[-4, 4]^2`.
    ///
    /// The expected sign uses radius squared one and
    /// the fixed counterclockwise circle-point order.
    #[test]
    fn incircle_unit_circle_axis_cases_track_radius_squared(x in -4_i32..=4, y in -4_i32..=4) {
        let a = p2(1.0, 0.0);
        let b = p2(0.0, 1.0);
        let c = p2(-1.0, 0.0);
        let d = p2(x as f64, y as f64);
        let radius_squared = x * x + y * y;
        let expected = if radius_squared < 1 {
            Sign::Positive
        } else if radius_squared > 1 {
            Sign::Negative
        } else {
            Sign::Zero
        };

        prop_assert_eq!(certified(incircle2(&a, &b, &c, &d, APPROX)), expected);
    }

    /// Require the integer determinant sign before and after positive scaling and reflection.
    ///
    /// Coordinates range from -32 through 31 and scales from one through 15. Scaling
    /// multiplies the determinant by the scale squared; negating x reverses it.
    #[test]
    fn orient2d_scaling_and_reflection_follow_determinant_sign(
        ax in -32_i32..32, ay in -32_i32..32,
        bx in -32_i32..32, by in -32_i32..32,
        cx in -32_i32..32, cy in -32_i32..32,
        scale in 1_i32..16,
    ) {
        // The determinant identity is the oracle, not a sampled approximate
        // coordinate. Reflection reverses the standard orientation determinant.
        let a = p2i(ax, ay);
        let b = p2i(bx, by);
        let c = p2i(cx, cy);

        let scaled = (
            scale2i(&a, scale),
            scale2i(&b, scale),
            scale2i(&c, scale),
        );
        let determinant = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        let expected = match determinant.cmp(&0) {
            std::cmp::Ordering::Less => Sign::Negative,
            std::cmp::Ordering::Equal => Sign::Zero,
            std::cmp::Ordering::Greater => Sign::Positive,
        };
        prop_assert_eq!(certified(orient2(&a, &b, &c, APPROX)), expected);
        prop_assert_eq!(certified(orient2(&scaled.0, &scaled.1, &scaled.2, APPROX)), expected);
        let reflected = (reflect_x(&a), reflect_x(&b), reflect_x(&c));
        prop_assert_eq!(
            certified(orient2(&reflected.0, &reflected.1, &reflected.2, APPROX)),
            expected.reversed()
        );
    }

    /// Compare certified incircle signs before/after an exact integer similarity.
    ///
    /// Coordinates range from -8 through 7, translations from -16 through 15, and
    /// positive scales from one through seven, including repeated or collinear sites.
    #[test]
    fn incircle2d_translation_and_positive_scaling_preserve_sign(
        ax in -8_i32..8, ay in -8_i32..8,
        bx in -8_i32..8, by in -8_i32..8,
        cx in -8_i32..8, cy in -8_i32..8,
        dx in -8_i32..8, dy in -8_i32..8,
        tx in -16_i32..16, ty in -16_i32..16,
        scale in 1_i32..8,
    ) {
        let a = p2i(ax, ay);
        let b = p2i(bx, by);
        let c = p2i(cx, cy);
        let d = p2i(dx, dy);
        let moved_scaled = (
            scale2i(&translate2i(&a, tx, ty), scale),
            scale2i(&translate2i(&b, tx, ty), scale),
            scale2i(&translate2i(&c, tx, ty), scale),
            scale2i(&translate2i(&d, tx, ty), scale),
        );

        prop_assert_eq!(
            certified(incircle2(&a, &b, &c, &d, APPROX)),
            certified(incircle2(
                &moved_scaled.0,
                &moved_scaled.1,
                &moved_scaled.2,
                &moved_scaled.3,
                APPROX,
            ))
        );
    }
}

/// On the plane of the unit right triangle, y = 2 misses the entire
/// triangle while `[0, 1]` on y = 0 is its base. Extending either segment
/// along positive x preserves this distinction. Both classifiers stop at
/// the supporting plane and leave the planar contact question open.
#[test]
fn coplanar_candidates_include_misses_and_shared_edges() {
    use hyperlimit::{
        PredicatePolicy, RayTriangleIntersection, SegmentTriangleIntersection,
        classify_ray_triangle3_intersection_report, classify_segment_triangle3_intersection_report,
    };
    let a = p3(0., 0., 0.);
    let b = p3(1., 0., 0.);
    let c = p3(0., 1., 0.);
    let direction = p3(1., 0., 0.);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        for (p, q) in [(p3(2., 2., 0.), p3(3., 2., 0.)), (a.clone(), b.clone())] {
            #[cfg(feature = "dispatch-trace")]
            let recording = {
                hyperreal::dispatch_trace::reset();
                hyperreal::dispatch_trace::recording_scope()
            };
            let segment = certified(classify_segment_triangle3_intersection_report(
                &p, &q, &a, &b, &c, policy,
            ))
            .unwrap();
            let ray = certified(classify_ray_triangle3_intersection_report(
                &p, &direction, &a, &b, &c, policy,
            ));
            assert_eq!(segment.relation, SegmentTriangleIntersection::Coplanar);
            assert_eq!(ray.relation, RayTriangleIntersection::Coplanar);
            assert!(segment.relation.may_intersect());
            assert!(ray.relation.may_intersect());
            assert!(!segment.has_candidate_point());
            assert!(!ray.has_candidate_point());
            #[cfg(feature = "dispatch-trace")]
            {
                drop(recording);
                let calls = hyperreal::dispatch_trace::take_trace();
                for (operation, path, count) in [
                    ("segment_triangle3_report", "plane-event-replay", 1),
                    ("ray_triangle3_report", "ray-plane-replay", 1),
                    ("orient3d", "exact-word-rational-det3-filter", 2),
                    ("real_op", "sub-ref", 14),
                    ("resolve_real_sign_direct", "structural-real-facts", 2),
                ] {
                    assert_eq!(calls.path_count("hyperlimit", operation, path), count);
                }
                assert_eq!(calls.layer_count("hyperlimit"), 20);
            }
            certified(segment.validate_against_sources(&p, &q, &a, &b, &c, policy)).unwrap();
            certified(ray.validate_against_sources(&p, &direction, &a, &b, &c, policy)).unwrap();
        }
    }
}
