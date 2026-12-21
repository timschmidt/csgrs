//! Acquire the pinned control mesh and prepare its OBJ convex-hull proxy for
//! the Rust and native comparison runners. Both benchmark packages share the
//! same archive and control-member verification.

use std::{
    fs::File,
    io::BufReader,
    path::{Path, PathBuf},
};

/// Shared opt-in, target-directory resolution and content-verified publication.
#[path = "../../crates/hypermesh/competitive/yeahright.rs"]
mod control;

/// Return the verified full-resolution OBJ after enforcing benchmark opt-in.
pub use control::control_mesh_path;
/// Read the verified full-resolution mesh as UTF-8 text.
pub fn control_mesh_source() -> String {
    control::control_mesh_source()
}
/// Read the runtime opt-in flag without acquiring the fixture.
pub use control::enabled;

/// Byte count of the comparison hull emitted from the pinned control mesh.
const HULL_BYTES: u64 = 19_590;
/// SHA-256 of the serialized proxy shared with the native runners.
const HULL_SHA256: &str = "db6ce67c1578f03f20df46b49d53941e59e8d9f2febf3241c2e4301089b0aec8";

/// Return the pinned OBJ proxy in the same directory as the verified control.
/// Rebuild a missing or mismatched proxy by importing the control, taking its
/// convex hull and projecting the result through the OBJ writer. A derivation
/// or digest mismatch panics before publication. Native runners can read the
/// completed file at the existing fixture path.
pub fn boolean_hull_path() -> PathBuf {
    cached_hull(&control_mesh_path())
}

/// Derive the proxy beside an already verified control input. Existing hulls
/// must match the pinned byte count and digest before reuse.
fn cached_hull(control: &Path) -> PathBuf {
    let hull_path = control.with_file_name("yeahright_boolean_hull.obj");
    control::ensure_verified(&hull_path, Some(HULL_BYTES), HULL_SHA256, |temporary| {
        let file = File::open(control).unwrap_or_else(|error| {
            panic!(
                "failed to open YeahRight control mesh {}: {error}",
                control.display()
            )
        });
        let source = csgrs::io::obj::from_obj(BufReader::new(file)).unwrap_or_else(|error| {
            panic!(
                "failed to import YeahRight control mesh {}: {error}",
                control.display()
            )
        });
        let hull = csgrs::solid::convex_hull(&source)
            .expect("YeahRight control points span a three-dimensional hull");
        csgrs::io::obj::write_obj(&hull, temporary, "yeahright_boolean_hull")
            .expect("write projected YeahRight convex hull");
    });
    hull_path
}

/// Check the projected hull consumed by both Rust and native comparison runners.
#[cfg(test)]
mod tests {
    /// Replace a same-length corrupt proxy from the real control fixture and
    /// check the repaired OBJ topology on a second, warm lookup.
    #[test]
    #[ignore = "requires YEAHRIGHT_BENCH=1 and the external benchmark fixture"]
    fn corrupt_yeahright_hull_is_rebuilt_before_reuse() {
        use super::{HULL_BYTES, cached_hull, control_mesh_path};

        let directory = tempfile::tempdir().unwrap();
        let local_control = directory.path().join("controlmesh.obj");
        std::fs::copy(control_mesh_path(), &local_control).unwrap();
        let hull = directory.path().join("yeahright_boolean_hull.obj");
        std::fs::write(&hull, vec![b' '; HULL_BYTES as usize]).unwrap();
        assert_eq!(cached_hull(&local_control), hull);
        let serialized = std::fs::read(&hull).unwrap();
        let mesh = csgrs::io::obj::from_obj(serialized.as_slice()).unwrap();
        assert_eq!((mesh.positions.len(), mesh.triangles.len()), (107, 210));
        assert!(mesh.has_paired_indexed_edges().unwrap());
        assert_eq!(cached_hull(&local_control), hull);
        assert_eq!(std::fs::read(hull).unwrap(), serialized);
    }
}
