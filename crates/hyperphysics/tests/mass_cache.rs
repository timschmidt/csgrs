//! Isolate refusal of the first thread-local mass cache allocation in a fresh test executable.

use hyperphysics::Real;
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;
#[path = "support/tetrahedron.rs"]
mod tetrahedron;
use tetrahedron::tetra_mesh;

/// Cache insertion may fail after integration. Two denials must return the
/// completed report, followed by an admitted insertion and a hit without growth.
#[test]
fn native_mass_cache_allocation_is_optional() {
    // Reproduce the inline fields of one cache row. Capture the allocation
    // layout selected by Vec on this target and verify each public-path refusal.
    /// Inline fields used to calibrate the first cache-table reservation on this target.
    type CacheRow = (
        std::sync::Arc<hypermesh::MeshRows<hypermesh::Point3>>,
        std::sync::Arc<hypermesh::MeshRows<hypermesh::Triangle>>,
        Real,
        hyperphysics::MassPropertyReport3,
    );
    let (reservation, layout) =
        test_allocation::try_refuse(None, 0, || Vec::<CacheRow>::new().try_reserve(1));
    assert!(reservation.is_err());
    let layout = layout.unwrap();
    let facets = tetra_mesh(1);
    let expected = facets
        .uniform_density_mass_properties(Real::from(6))
        .unwrap();
    let native = facets.to_hypermesh_exact().unwrap();
    let integrate =
        || hyperphysics::triangle_mesh_uniform_density_mass_properties(&native, Real::from(6));
    for _ in 0..2 {
        assert_eq!(
            test_allocation::refuse(Some(layout), 0, integrate).unwrap(),
            expected
        );
    }
    assert_eq!(integrate().unwrap(), expected);
    let (cached, refused) = test_allocation::try_refuse(Some(layout), 0, integrate);
    assert!(refused.is_none());
    assert_eq!(cached.unwrap(), expected);
}
