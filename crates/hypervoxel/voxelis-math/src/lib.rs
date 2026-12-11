//! Floating-point overlap helpers used by the legacy Voxelis voxelizer.
//!
//! These functions deliberately use scale-dependent or fixed tolerances. They
//! are suitable for sampled occupancy, not exact topology or certification.

use glam::DVec3;

/// Sample a legacy surface-occupancy decision for a triangle and a closed axis-aligned box.
/// Supply finite vertices and ordered finite corners at scales where the binary64
/// differences, dot products and cross products remain representable.
///
/// After a bounding-box rejection with absolute tolerance `1e-5`, a plane-side change
/// among box corners can accept the box even far from the bounded triangle. Other
/// acceptance paths test triangle vertices against the box, project box corners into
/// the triangle, and intersect triangle edges with box faces. This Boolean is a
/// rendering heuristic with no certificate or general error bound.
pub fn sample_triangle_cube_overlap(triangle: (DVec3, DVec3, DVec3), cube: (DVec3, DVec3)) -> bool {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("triangle_cube_intersection");

    let (tv0, tv1, tv2) = triangle;
    let (cube_min, cube_max) = cube;

    let tri_min = tv0.min(tv1).min(tv2);
    let tri_max = tv0.max(tv1).max(tv2);

    // Reject separated bounding boxes, retaining a small contact tolerance.
    let epsilon = 1e-5;
    if tri_max.x < cube_min.x - epsilon
        || tri_min.x > cube_max.x + epsilon
        || tri_max.y < cube_min.y - epsilon
        || tri_min.y > cube_max.y + epsilon
        || tri_max.z < cube_min.z - epsilon
        || tri_min.z > cube_max.z + epsilon
    {
        return false;
    }

    // Treat a cube that straddles the triangle plane as a conservative hit.
    let normal = (tv1 - tv0).cross(tv2 - tv0);
    let d = -normal.dot(tv0);

    let cube_points = [
        DVec3::new(cube_min.x, cube_min.y, cube_min.z),
        DVec3::new(cube_max.x, cube_min.y, cube_min.z),
        DVec3::new(cube_max.x, cube_max.y, cube_min.z),
        DVec3::new(cube_min.x, cube_max.y, cube_min.z),
        DVec3::new(cube_min.x, cube_min.y, cube_max.z),
        DVec3::new(cube_max.x, cube_min.y, cube_max.z),
        DVec3::new(cube_max.x, cube_max.y, cube_max.z),
        DVec3::new(cube_min.x, cube_max.y, cube_max.z),
    ];
    let sign = (normal.dot(cube_points[0]) + d).signum();

    for p in &cube_points[1..] {
        let new_sign = (normal.dot(*p) + d).signum();
        if (normal.dot(*p) + d).abs() < epsilon {
            continue;
        }
        if new_sign != sign {
            return true;
        }
    }

    if point_in_or_on_cube(tv0, cube)
        || point_in_or_on_cube(tv1, cube)
        || point_in_or_on_cube(tv2, cube)
    {
        return true;
    }

    for &vertex in &cube_points {
        if triangle_contains_projection(vertex, triangle) {
            return true;
        }
    }

    let triangle_edges = [(tv0, tv1), (tv1, tv2), (tv2, tv0)];
    let cube_faces = [
        // Front
        (
            cube_points[0],
            cube_points[1],
            cube_points[2],
            cube_points[3],
        ),
        // Back
        (
            cube_points[4],
            cube_points[5],
            cube_points[6],
            cube_points[7],
        ),
        // Bottom
        (
            cube_points[0],
            cube_points[1],
            cube_points[5],
            cube_points[4],
        ),
        // Top
        (
            cube_points[2],
            cube_points[3],
            cube_points[7],
            cube_points[6],
        ),
        // Left
        (
            cube_points[0],
            cube_points[3],
            cube_points[7],
            cube_points[4],
        ),
        // Right
        (
            cube_points[1],
            cube_points[2],
            cube_points[6],
            cube_points[5],
        ),
    ];

    for &edge in &triangle_edges {
        for &face in &cube_faces {
            if edge_quad_intersection(edge, face) {
                return true;
            }
        }
    }

    false
}

/// Tests whether `point` lies within or near an axis-aligned cube.
///
/// The boundary tolerance is `1e-8` times the cube diagonal. A box with a
/// diagonal below `1e-8` uses a ball of radius `1e-8` around its minimum corner.
pub fn point_in_or_on_cube(point: DVec3, cube: (DVec3, DVec3)) -> bool {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("point_in_or_on_cube");

    let (cube_min, cube_max) = cube;

    let cube_size = (cube_max - cube_min).length();
    let epsilon = cube_size * 1e-8;

    if cube_size < 1e-8 {
        return (point - cube_min).length() <= 1e-8;
    }

    point.x >= cube_min.x - epsilon
        && point.x <= cube_max.x + epsilon
        && point.y >= cube_min.y - epsilon
        && point.y <= cube_max.y + epsilon
        && point.z >= cube_min.z - epsilon
        && point.z <= cube_max.z + epsilon
}

/// Tests the barycentric projection of `point` against a triangle.
///
/// A Gram determinant of absolute magnitude below `1e-8` returns false, including
/// for some small nondegenerate triangles. Otherwise both computed barycentric
/// coordinates and their sum are checked against the closed triangle. The point
/// may be off the triangle plane.
pub fn triangle_contains_projection(point: DVec3, triangle: (DVec3, DVec3, DVec3)) -> bool {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("point_in_or_on_triangle");

    let (a, b, c) = triangle;
    let v0 = b - a;
    let v1 = c - a;
    let v2 = point - a;

    let dot00 = v0.dot(v0);
    let dot01 = v0.dot(v1);
    let dot02 = v0.dot(v2);
    let dot11 = v1.dot(v1);
    let dot12 = v1.dot(v2);

    let denom = dot00 * dot11 - dot01 * dot01;
    if denom.abs() < 1e-8 {
        return false;
    }
    let inv_denom = 1.0 / denom;

    let u = (dot11 * dot02 - dot01 * dot12) * inv_denom;
    let v = (dot00 * dot12 - dot01 * dot02) * inv_denom;

    u >= 0.0 && v >= 0.0 && (u + v) <= 1.0
}

/// Tests whether a segment crosses the interior or boundary of a planar quad.
///
/// Supply a perimeter-ordered planar quad with a nondegenerate first triangle.
/// The first three vertices define the unit normal. A segment whose normal
/// displacement has magnitude below `1e-8` returns false, including a coplanar
/// segment. The intersection parameter includes both endpoints, and the quad
/// is split on diagonal `(0, 2)`.
pub fn edge_quad_intersection(edge: (DVec3, DVec3), quad: (DVec3, DVec3, DVec3, DVec3)) -> bool {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("edge_quad_intersection");

    let (e1, e2) = edge;

    let normal = (quad.1 - quad.0).cross(quad.2 - quad.0).normalize();
    let denom = normal.dot(e2 - e1);
    if denom.abs() < 1e-8 {
        return false;
    }

    let t = normal.dot(quad.0 - e1) / denom;
    if !(0.0..=1.0).contains(&t) {
        return false;
    }

    let intersection_point = e1 + t * (e2 - e1);

    quad_contains_projection(intersection_point, quad)
}

/// Tests the barycentric projection of `point` against either triangle of a quad.
///
/// The diagonal from corner zero to corner two splits the quad. Each triangle
/// uses its own plane and the Gram threshold of [`triangle_contains_projection`].
pub fn quad_contains_projection(point: DVec3, quad: (DVec3, DVec3, DVec3, DVec3)) -> bool {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("point_in_quad");

    let (a, b, c, d) = quad;

    triangle_contains_projection(point, (a, b, c)) || triangle_contains_projection(point, (a, c, d))
}

/// Compatibility name for [`sample_triangle_cube_overlap`], the legacy occupancy sampler.
#[deprecated(note = "use sample_triangle_cube_overlap for legacy sampled occupancy")]
pub fn triangle_cube_intersection(triangle: (DVec3, DVec3, DVec3), cube: (DVec3, DVec3)) -> bool {
    sample_triangle_cube_overlap(triangle, cube)
}

/// Compatibility name for [`triangle_contains_projection`]. The point may be off-plane.
#[deprecated(note = "use triangle_contains_projection")]
pub fn point_in_or_on_triangle(point: DVec3, triangle: (DVec3, DVec3, DVec3)) -> bool {
    triangle_contains_projection(point, triangle)
}

/// Compatibility name for [`quad_contains_projection`], using two projected triangle tests.
#[deprecated(note = "use quad_contains_projection")]
pub fn point_in_quad(point: DVec3, quad: (DVec3, DVec3, DVec3, DVec3)) -> bool {
    quad_contains_projection(point, quad)
}

// Include the package guide in Cargo's documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
mod readme_examples {}

#[cfg(test)]
mod tests {
    //! Independent placement and tolerance fixtures for the floating sampler.

    use super::*;

    mod test_point_in_or_on_cube {
        //! Closed box containment at ordinary and collapsed scales.

        use super::*;

        /// The cube midpoint satisfies every inclusive coordinate bound.
        #[test]
        fn test_inside_cube() {
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));

            assert!(point_in_or_on_cube(DVec3::new(0.5, 0.5, 0.5), cube));
        }

        /// Face-center samples exercise both limits on each of the three axes.
        #[test]
        fn test_face_centers() {
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));

            assert!(point_in_or_on_cube(DVec3::new(0.0, 0.5, 0.5), cube));
            assert!(point_in_or_on_cube(DVec3::new(1.0, 0.5, 0.5), cube));
            assert!(point_in_or_on_cube(DVec3::new(0.5, 0.0, 0.5), cube));
            assert!(point_in_or_on_cube(DVec3::new(0.5, 1.0, 0.5), cube));
            assert!(point_in_or_on_cube(DVec3::new(0.5, 0.5, 0.0), cube));
            assert!(point_in_or_on_cube(DVec3::new(0.5, 0.5, 1.0), cube));
        }

        /// The four samples each lie on two coordinate planes of the box.
        #[test]
        fn test_edge_midpoints() {
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));

            assert!(point_in_or_on_cube(DVec3::new(0.0, 0.0, 0.5), cube));
            assert!(point_in_or_on_cube(DVec3::new(1.0, 1.0, 0.5), cube));
            assert!(point_in_or_on_cube(DVec3::new(0.5, 0.0, 0.0), cube));
            assert!(point_in_or_on_cube(DVec3::new(0.5, 1.0, 1.0), cube));
        }

        /// All eight choices of lower and upper endpoints are included.
        #[test]
        fn test_at_vertices() {
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));

            assert!(point_in_or_on_cube(DVec3::new(0.0, 0.0, 0.0), cube));
            assert!(point_in_or_on_cube(DVec3::new(1.0, 0.0, 0.0), cube));
            assert!(point_in_or_on_cube(DVec3::new(0.0, 1.0, 0.0), cube));
            assert!(point_in_or_on_cube(DVec3::new(0.0, 0.0, 1.0), cube));
            assert!(point_in_or_on_cube(DVec3::new(1.0, 1.0, 0.0), cube));
            assert!(point_in_or_on_cube(DVec3::new(1.0, 0.0, 1.0), cube));
            assert!(point_in_or_on_cube(DVec3::new(0.0, 1.0, 1.0), cube));
            assert!(point_in_or_on_cube(DVec3::new(1.0, 1.0, 1.0), cube));
        }

        /// Moving beyond each of the six limits by a tenth is rejected.
        #[test]
        fn test_outside_cube() {
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));

            assert!(!point_in_or_on_cube(DVec3::new(-0.1, 0.5, 0.5), cube));
            assert!(!point_in_or_on_cube(DVec3::new(1.1, 0.5, 0.5), cube));
            assert!(!point_in_or_on_cube(DVec3::new(0.5, -0.1, 0.5), cube));
            assert!(!point_in_or_on_cube(DVec3::new(0.5, 1.1, 0.5), cube));
            assert!(!point_in_or_on_cube(DVec3::new(0.5, 0.5, -0.1), cube));
            assert!(!point_in_or_on_cube(DVec3::new(0.5, 0.5, 1.1), cube));
        }

        /// A 1e-5 displacement exceeds the unit box’s diagonal-scaled padding.
        #[test]
        fn test_very_close_to_cube_but_outside() {
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            let epsilon = 1e-5;

            assert!(!point_in_or_on_cube(
                DVec3::new(1.0 + epsilon, 0.5, 0.5),
                cube
            ));
            assert!(!point_in_or_on_cube(
                DVec3::new(0.5, 1.0 + epsilon, 0.5),
                cube
            ));
            assert!(!point_in_or_on_cube(
                DVec3::new(0.5, 0.5, 1.0 + epsilon),
                cube
            ));
        }

        /// The center remains accepted by the ordinary-diagonal path.
        #[test]
        fn test_at_center_of_cube() {
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));

            assert!(point_in_or_on_cube(DVec3::new(0.5, 0.5, 0.5), cube));
        }

        /// A collapsed box uses a fixed radial cutoff for nearby points.
        #[test]
        fn test_degenerate_cube() {
            let point_cube = (DVec3::splat(2.0), DVec3::splat(2.0));

            assert!(point_in_or_on_cube(DVec3::splat(2.0), point_cube));
            assert!(point_in_or_on_cube(
                DVec3::new(2.0 + 0.5e-8, 2.0, 2.0),
                point_cube
            ));
            assert!(!point_in_or_on_cube(
                DVec3::new(2.0 + 2.0e-8, 2.0, 2.0),
                point_cube
            ));
        }
    }

    mod test_point_in_or_on_triangle {
        //! Barycentric membership for projections onto the unit right triangle.

        use super::*;

        /// Interior barycentric weights place the projected point inside the triangle.
        #[test]
        fn test_inside_triangle() {
            let triangle = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );

            assert!(triangle_contains_projection(
                DVec3::new(0.25, 0.25, 0.0),
                triangle
            ));
        }

        /// The three edge midpoints include the boundary where the weights sum to one.
        #[test]
        fn test_on_edges() {
            let triangle = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );

            assert!(triangle_contains_projection(
                DVec3::new(0.5, 0.0, 0.0),
                triangle
            ));
            assert!(triangle_contains_projection(
                DVec3::new(0.0, 0.5, 0.0),
                triangle
            ));
            assert!(triangle_contains_projection(
                DVec3::new(0.5, 0.5, 0.0),
                triangle
            ));
        }

        /// Each triangle vertex is a closed barycentric endpoint.
        #[test]
        fn test_on_vertices() {
            let triangle = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );

            assert!(triangle_contains_projection(
                DVec3::new(0.0, 0.0, 0.0),
                triangle
            ));
            assert!(triangle_contains_projection(
                DVec3::new(1.0, 0.0, 0.0),
                triangle
            ));
            assert!(triangle_contains_projection(
                DVec3::new(0.0, 1.0, 0.0),
                triangle
            ));
        }

        /// Violating any of the three barycentric inequalities rejects the projection.
        #[test]
        fn test_outside_triangle_same_plane() {
            let triangle = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );

            assert!(!triangle_contains_projection(
                DVec3::new(1.0, 1.0, 0.0),
                triangle
            ));
            assert!(!triangle_contains_projection(
                DVec3::new(-0.1, 0.5, 0.0),
                triangle
            ));
            assert!(!triangle_contains_projection(
                DVec3::new(0.5, -0.1, 0.0),
                triangle
            ));
        }

        /// Small but resolvable excursions beyond triangle edges remain outside.
        #[test]
        fn test_very_close_to_triangle_but_outside() {
            let triangle = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            let epsilon = 1e-5;

            assert!(!triangle_contains_projection(
                DVec3::new(1.0 + epsilon, 0.0, 0.0),
                triangle
            ));
            assert!(!triangle_contains_projection(
                DVec3::new(0.0, 1.0 + epsilon, 0.0),
                triangle
            ));
            assert!(!triangle_contains_projection(
                DVec3::new(-epsilon, -epsilon, 0.0),
                triangle
            ));
        }

        /// The arithmetic mean of the vertices has three equal barycentric weights.
        #[test]
        fn test_at_centroid_of_triangle() {
            let triangle = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );

            let centroid = (triangle.0 + triangle.1 + triangle.2) / 3.0;
            assert!(triangle_contains_projection(centroid, triangle));
        }
    }

    mod test_edge_quad_intersection {
        //! Segment parameters and the parallel cutoff on a planar unit square.

        use super::*;

        /// A coplanar segment beyond the square produces no crossing.
        #[test]
        fn test_edge_completely_outside_quad() {
            let edge = (DVec3::new(1.5, 1.5, 0.0), DVec3::new(2.0, 1.5, 0.0));
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(!edge_quad_intersection(edge, quad));
        }

        /// The segment crosses the square through its center at parameter one half.
        #[test]
        fn test_edge_intersecting_quad_not_touching_vertices_or_edges() {
            let edge = (DVec3::new(0.5, 0.5, -0.5), DVec3::new(0.5, 0.5, 0.5));
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(edge_quad_intersection(edge, quad));
        }

        /// A parallel segment displaced above the quad cannot cross its plane.
        #[test]
        fn test_edge_parallel_to_quad_outside() {
            let edge = (DVec3::new(0.0, 0.0, 1.0), DVec3::new(1.0, 0.0, 1.0));
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(!edge_quad_intersection(edge, quad));
        }

        /// A vertical segment crosses the plane just beyond the square’s x boundary.
        #[test]
        fn test_edge_very_close_to_quad_but_outside() {
            let edge = (DVec3::new(1.0 + 1e-4, 0.5, 0.0), DVec3::new(2.0, 0.5, 0.0));
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(!edge_quad_intersection(edge, quad));
        }
    }

    mod test_point_in_quad {
        //! Projected membership on both sides of the quad diagonal.

        use super::*;

        /// Both triangle pieces share the square center on their diagonal.
        #[test]
        fn test_point_inside_quad() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(quad_contains_projection(DVec3::new(0.5, 0.5, 0.0), quad));
        }

        /// Midpoints of perimeter edges belong to the projected quad.
        #[test]
        fn test_point_on_quad_edge() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(quad_contains_projection(DVec3::new(0.5, 0.0, 0.0), quad));
            assert!(quad_contains_projection(DVec3::new(1.0, 0.5, 0.0), quad));
            assert!(quad_contains_projection(DVec3::new(0.5, 1.0, 0.0), quad));
            assert!(quad_contains_projection(DVec3::new(0.0, 0.5, 0.0), quad));
        }

        /// The four authored corners are included by the triangle union.
        #[test]
        fn test_point_on_quad_vertex() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(quad_contains_projection(DVec3::new(0.0, 0.0, 0.0), quad));
            assert!(quad_contains_projection(DVec3::new(1.0, 0.0, 0.0), quad));
            assert!(quad_contains_projection(DVec3::new(1.0, 1.0, 0.0), quad));
            assert!(quad_contains_projection(DVec3::new(0.0, 1.0, 0.0), quad));
        }

        /// Projections beyond each of the four outer limits are rejected.
        #[test]
        fn test_point_outside_quad() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(!quad_contains_projection(DVec3::new(-0.5, 0.5, 0.0), quad));
            assert!(!quad_contains_projection(DVec3::new(1.5, 0.5, 0.0), quad));
            assert!(!quad_contains_projection(DVec3::new(0.5, -0.5, 0.0), quad));
            assert!(!quad_contains_projection(DVec3::new(0.5, 1.5, 0.0), quad));
        }

        /// An off-plane point projects inside the triangulated folded quad.
        #[test]
        fn test_point_in_non_planar_quad() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 1.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(quad_contains_projection(DVec3::new(0.5, 0.5, 0.25), quad));
        }

        /// A displaced point misses both triangles of the folded quad.
        #[test]
        fn test_point_outside_non_planar_quad() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 1.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(!quad_contains_projection(DVec3::new(0.5, 0.5, 1.0), quad));
        }

        /// A point midway along the lower edge is included.
        #[test]
        fn test_point_on_vertex() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(quad_contains_projection(DVec3::new(0.5, 0.0, 0.0), quad));
        }

        /// A projection diagonally beyond a corner misses the square.
        #[test]
        fn test_point_outside_vertex() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(!quad_contains_projection(DVec3::new(-0.5, -0.5, 0.0), quad));
        }

        /// A projection just beyond the left edge is outside.
        #[test]
        fn test_point_outside_edge_not_touching_vertex() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(!quad_contains_projection(DVec3::new(0.5, -0.5, 0.0), quad));
        }

        /// A distant in-plane point misses both triangle pieces.
        #[test]
        fn test_point_far_from_quad() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(!quad_contains_projection(
                DVec3::new(10.0, 10.0, 10.0),
                quad
            ));
        }

        /// A sample on the splitting diagonal belongs to the union.
        #[test]
        fn test_point_on_diagonal() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            assert!(quad_contains_projection(DVec3::new(0.5, 0.5, 0.0), quad));
        }

        /// The midpoint on the upper edge remains part of the closed quad.
        #[test]
        fn test_point_on_boundary_not_edge_or_vertex() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );

            assert!(quad_contains_projection(DVec3::new(0.5, 0.5, 0.0), quad));
        }

        /// The center survives the split along the shared diagonal.
        #[test]
        fn test_point_at_center_of_quad() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );

            assert!(quad_contains_projection(DVec3::new(0.5, 0.5, 0.0), quad));
        }

        /// An x excursion of 1e-4 is outside the projected square.
        #[test]
        fn test_point_very_close_to_quad_but_outside() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );

            assert!(!quad_contains_projection(
                DVec3::new(1.0 + 1e-4, 0.5, 0.0),
                quad
            ));
        }

        /// A point 1e-6 inside the right edge is retained.
        #[test]
        fn test_point_very_close_to_quad_but_inside() {
            let quad = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(1.0, 1.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            let point = DVec3::new(1.0 - 1e-6, 0.5, 0.0);
            assert!(quad_contains_projection(point, quad));
        }
    }

    mod test_triangle_cube_intersection {
        //! Legacy occupancy for separated, crossing and touching configurations.

        use super::*;

        /// A triangle strictly inside the unit box occupies it.
        #[test]
        fn test_triangle_completely_inside_cube() {
            let triangle = (
                DVec3::new(0.25, 0.25, 0.25),
                DVec3::new(0.75, 0.25, 0.25),
                DVec3::new(0.25, 0.75, 0.25),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(sample_triangle_cube_overlap(triangle, cube));
        }

        /// Separated bounding boxes reject a translated triangle.
        #[test]
        fn test_triangle_completely_outside_cube() {
            let triangle = (
                DVec3::new(1.5, 1.5, 1.5),
                DVec3::new(2.5, 1.5, 1.5),
                DVec3::new(1.5, 2.5, 1.5),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(!sample_triangle_cube_overlap(triangle, cube));
        }

        /// A collinear triple with one internal vertex occupies the box.
        #[test]
        fn test_triangle_vertex_inside_cube() {
            let triangle = (
                DVec3::new(-0.5, 0.5, 0.5),
                DVec3::new(0.5, 0.5, 0.5),
                DVec3::new(1.5, 0.5, 0.5),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(sample_triangle_cube_overlap(triangle, cube));
        }

        /// A triangle with edges entering the box is accepted.
        #[test]
        fn test_triangle_edge_intersects_cube() {
            let triangle = (
                DVec3::new(-0.5, 0.5, 0.5),
                DVec3::new(0.5, 0.5, 0.5),
                DVec3::new(0.5, 1.5, 0.5),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(sample_triangle_cube_overlap(triangle, cube));
        }

        /// A vertical triangle crossing the box is accepted.
        #[test]
        fn test_triangle_face_intersects_cube() {
            let triangle = (
                DVec3::new(0.5, 0.5, -0.5),
                DVec3::new(0.5, 0.5, 0.5),
                DVec3::new(0.5, 1.5, 0.5),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(sample_triangle_cube_overlap(triangle, cube));
        }

        /// A positive gap along z separates the entire cube from the triangle.
        #[test]
        fn test_cube_above_triangle_no_intersection() {
            let triangle = (
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(1.0, 0.0, 0.0),
                DVec3::new(0.0, 1.0, 0.0),
            );
            let cube = (DVec3::new(0.5, 0.5, 0.5), DVec3::new(1.5, 1.5, 1.5));
            assert!(!sample_triangle_cube_overlap(triangle, cube));
        }

        /// Crossing, above, single-vertex, parallel-separated and contained cases share the public sampler.
        #[test]
        fn test_triangle_crosses_cube() {
            // Crosses the cube.
            let triangle = (
                DVec3::new(-0.5, 0.5, 0.5),
                DVec3::new(1.5, 0.5, 0.5),
                DVec3::new(0.5, 2.0, 0.5),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(sample_triangle_cube_overlap(triangle, cube));

            // Completely outside and above the cube.
            let triangle = (
                DVec3::new(0.5, 1.5, 1.5),
                DVec3::new(1.5, 1.5, 1.5),
                DVec3::new(1.0, 2.0, 1.5),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(!sample_triangle_cube_overlap(triangle, cube));

            // One vertex lies inside the cube.
            let triangle = (
                DVec3::new(0.5, 0.5, 0.5),
                DVec3::new(2.0, 2.0, 2.0),
                DVec3::new(1.5, 1.5, 2.0),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(sample_triangle_cube_overlap(triangle, cube));

            // Parallel to a cube face but fully outside.
            let triangle = (
                DVec3::new(1.5, 0.5, 0.5),
                DVec3::new(2.5, 0.5, 0.5),
                DVec3::new(2.0, 1.5, 0.5),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(!sample_triangle_cube_overlap(triangle, cube));

            // Fully inside the cube.
            let triangle = (
                DVec3::new(0.2, 0.2, 0.2),
                DVec3::new(0.8, 0.2, 0.2),
                DVec3::new(0.5, 0.8, 0.2),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(sample_triangle_cube_overlap(triangle, cube));
        }

        /// Negative octant bounds are disjoint from the unit cube.
        #[test]
        fn test_no_intersection_triangle_behind_cube() {
            let triangle = (
                DVec3::new(-1.5, -1.5, -1.5),
                DVec3::new(-1.0, -1.5, -1.5),
                DVec3::new(-1.5, -1.0, -1.5),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(!sample_triangle_cube_overlap(triangle, cube));
        }

        /// A horizontal triangle half a unit above the face is rejected.
        #[test]
        fn test_triangle_parallel_to_cube_face_no_intersection() {
            let triangle = (
                DVec3::new(0.0, 0.0, 1.5),
                DVec3::new(1.0, 0.0, 1.5),
                DVec3::new(0.0, 1.0, 1.5),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(!sample_triangle_cube_overlap(triangle, cube));
        }

        /// A collinear triangle lying on the top face still touches.
        #[test]
        fn test_triangle_touching_cube_face() {
            let triangle = (
                DVec3::new(0.5, 0.5, 1.0),
                DVec3::new(0.75, 0.25, 1.0),
                DVec3::new(0.25, 0.75, 1.0),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(sample_triangle_cube_overlap(triangle, cube));
        }

        /// Disjoint heights reject overlapping xy projections.
        #[test]
        fn test_triangle_overlapping_cube_face_no_intersection() {
            let triangle = (
                DVec3::new(0.5, 0.5, 2.0),
                DVec3::new(1.5, 0.5, 2.0),
                DVec3::new(0.5, 1.5, 2.0),
            );
            let cube = (DVec3::new(0.0, 0.0, 0.0), DVec3::new(1.0, 1.0, 1.0));
            assert!(!sample_triangle_cube_overlap(triangle, cube));
        }
    }
}
