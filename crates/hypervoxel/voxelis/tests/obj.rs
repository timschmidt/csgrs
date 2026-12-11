//! Exercise the triangle OBJ file adapter used by the surface voxelizer.

use glam::{DVec3, IVec3};
use std::io::Write;
use voxelis::io::Obj;

/// Read through the same filesystem entry point as the command-line voxelizer.
fn from_text(text: &str) -> Obj {
    let mut file = tempfile::NamedTempFile::new().unwrap();
    file.write_all(text.as_bytes()).unwrap();
    Obj::parse(&file.path())
}

/// Blank lines and comments have no geometry. Negative references count back
/// from the face line and positive forward references retain absolute indices.
#[test]
fn triangle_references_and_vertex_bounds() {
    let obj =
        from_text("\n # example\nv -3 4 0\nv 2 0 5\nf -2 -1 3 # forward third corner\nv 1 -1 2\n");
    assert_eq!(obj.faces, [IVec3::new(1, 2, 3)]);
    assert_eq!(obj.aabb, (DVec3::new(-3., -1., 0.), DVec3::new(2., 4., 5.)));
    assert_eq!(obj.size, DVec3::splat(5.));
}

/// The reader cannot represent a polygon as a single three-index face.
#[test]
fn polygon_does_not_become_its_first_three_corners() {
    assert!(
        std::panic::catch_unwind(|| from_text("v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n"))
            .is_err()
    );
}

/// An empty OBJ has no occupied coordinate interval and zero extent.
#[test]
fn empty_records_have_zero_extent() {
    let obj = from_text("# empty\n");
    assert!(obj.vertices.is_empty() && obj.faces.is_empty());
    assert!(obj.aabb.0.cmpgt(obj.aabb.1).all());
    assert_eq!(obj.size, DVec3::ZERO);
}

/// Specifying an impossible source position or a coordinate outside the
/// finite binary64 mesh domain must yield a typed input error.
#[test]
fn invalid_indices_and_positions_return_invalid_data() {
    for record in [
        "f 0 1 1",
        "f -2 1 1",
        "f 2 1 1",
        "f 1/2 1 1",
        "f 1 1",
        "v 0 NaN 1",
        "v 2 1",
        "v inf 0 0",
        "v -1.7e308 0 0\nv 1.7e308 0 0",
    ] {
        let source = format!("v 1 2 3\n{record}\n");
        let error = Obj::read(source.as_bytes()).err().unwrap();
        assert_eq!(error.kind(), std::io::ErrorKind::InvalidData, "{record}");
    }
}
