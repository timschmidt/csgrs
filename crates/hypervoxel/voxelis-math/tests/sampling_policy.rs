//! Compatibility of the approximate surface and projection queries.
use glam::DVec3;
use voxelis_math::{
    quad_contains_projection, sample_triangle_cube_overlap, triangle_contains_projection,
};

/// The legacy slab accepts every integer unit box straddling the plane with
/// overlapping xy bounds, including boxes strictly beyond the hypotenuse.
#[test]
fn mixed_lattice_preserves_the_legacy_occupancy_policy() {
    let triangle = (DVec3::ZERO, 20.0 * DVec3::X, 20.0 * DVec3::Y);
    for y in -6..26 {
        for x in -6..26 {
            for z in [-0.5, 4.0] {
                let min = DVec3::new(x as f64, y as f64, z);
                let expected = z < 0.0 && (-1..=20).contains(&x) && (-1..=20).contains(&y);
                assert_eq!(
                    sample_triangle_cube_overlap(triangle, (min, min + DVec3::ONE)),
                    expected,
                    "box {min}"
                );
            }
        }
    }
}

/// Compatibility names retain plane-straddling acceptance and off-plane projection.
#[test]
#[allow(deprecated, reason = "verify the three public migration wrappers")]
fn previous_names_replay_the_documented_queries() {
    let triangle = (DVec3::ZERO, 4.0 * DVec3::X, 4.0 * DVec3::Y);
    let cube = (DVec3::new(3.0, 3.0, -0.5), DVec3::new(4.0, 4.0, 0.5));
    let point = DVec3::new(0.5, 0.5, 31.0);
    let quad = (DVec3::ZERO, DVec3::X, DVec3::X + DVec3::Y, DVec3::Y);
    assert!(voxelis_math::triangle_cube_intersection(triangle, cube));
    assert!(voxelis_math::point_in_or_on_triangle(point, triangle));
    assert!(voxelis_math::point_in_quad(point, quad));
    assert!(triangle_contains_projection(point, triangle));
    assert!(quad_contains_projection(point, quad));
    assert!(!triangle_contains_projection(
        point,
        (DVec3::ZERO, DVec3::X, DVec3::X)
    ));
}
