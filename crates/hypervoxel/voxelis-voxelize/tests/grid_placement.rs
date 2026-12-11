//! Public OBJ placement across chunk boundaries and nonunit sampling scales.
use glam::IVec3;
use voxelis::{MaxDepth, io::Obj, spatial::VoxOpsRead};
use voxelis_voxelize::Voxelizer;

/// Parse a mesh whose unused minimum vertex establishes a translated sampling origin.
fn translated_mesh() -> Obj {
    Obj::read(
        &b"v -8 -4 -2\nv -6.875 -3.875 -1.625\nv -7.5 -4 -2\nv -7.875 -3.75 -2\nf 2 3 4\n"[..],
    )
    .unwrap()
}

/// Inspect a finest-level cell through the model's owning store.
fn cell(v: &Voxelizer, chunk: IVec3, local: IVec3) -> Option<i32> {
    v.model
        .chunks
        .get(&chunk)?
        .get(&v.model.interner.read(), local)
}

/// A half-unit chunk with four cells per axis gives one-eighth-unit sampling.
#[test]
fn referenced_vertices_use_chunk_and_local_units() {
    let mut v = Voxelizer::empty(MaxDepth::new(2), 0.5, translated_mesh(), 65536);
    v.simple_voxelize();
    for (chunk, local) in [
        (IVec3::new(2, 0, 0), IVec3::new(1, 1, 3)),
        (IVec3::X, IVec3::ZERO),
        (IVec3::ZERO, IVec3::new(1, 2, 0)),
    ] {
        assert_eq!(cell(&v, chunk, local), Some(1));
    }
    assert_eq!(v.model.chunks.len(), 3);
    assert_eq!(cell(&v, IVec3::ZERO, IVec3::ZERO), None);
}

/// The maximum vertex belongs to the half-open chunk at floor(extent / edge).
#[test]
fn dense_dimensions_are_measured_in_chunks() {
    for (edge, dimensions) in [(0.5, IVec3::new(3, 1, 1)), (2.0, IVec3::ONE)] {
        let v = Voxelizer::new(MaxDepth::new(2), edge, translated_mesh(), 65536);
        assert_eq!(v.model.world_bounds, dimensions);
    }
}

/// A triangle on the shared face of two chunks touches a closed cell on each side.
#[test]
fn boundary_triangle_reaches_both_chunks() {
    let mesh = Obj::read(&b"v 0 0 0\nv 2 0.25 0.25\nv 2 0.375 0.25\nv 2 0.25 0.375\nf 2 3 4\n"[..])
        .unwrap();
    let mut v = Voxelizer::empty(MaxDepth::new(2), 2.0, mesh, 65536);
    v.voxelize();
    assert_eq!(cell(&v, IVec3::ZERO, IVec3::new(3, 0, 0)), Some(1));
    assert_eq!(cell(&v, IVec3::X, IVec3::ZERO), Some(1));
    assert_eq!(v.model.chunks.len(), 2);
}

/// A sparse chunk index can fit even when its global finest-cell index exceeds i32.
#[test]
fn distant_sparse_site_preserves_low_cell_bits() {
    for surface in [false, true] {
        let mesh = Obj::read(&b"v 0 0 0\nv 1073741824.625 0.125 0.125\nf 2 2 2\n"[..]).unwrap();
        let mut v = Voxelizer::empty(MaxDepth::new(2), 1.0, mesh, 65536);
        if surface {
            v.voxelize();
        } else {
            v.simple_voxelize();
        }
        assert_eq!(v.model.chunks.len(), 1);
        assert_eq!(
            cell(&v, IVec3::new(1 << 30, 0, 0), IVec3::new(2, 0, 0)),
            Some(1)
        );
    }
}

/// Invalid world scales fail before constructing a grid or applying writes.
#[test]
fn invalid_chunk_edges_and_changed_scale_are_rejected() {
    use std::panic::{AssertUnwindSafe, catch_unwind};
    for edge in [0.0, -1.0, f32::INFINITY, f32::NAN] {
        assert!(
            catch_unwind(|| Voxelizer::empty(MaxDepth::new(1), edge, translated_mesh(), 65536))
                .is_err()
        );
        assert!(
            catch_unwind(|| Voxelizer::new(MaxDepth::new(1), edge, translated_mesh(), 65536))
                .is_err()
        );
    }
    let mut v = Voxelizer::empty(MaxDepth::new(1), 1.0, translated_mesh(), 65536);
    v.model.chunk_world_size = 0.0;
    assert!(catch_unwind(AssertUnwindSafe(|| v.simple_voxelize())).is_err());
    assert!(catch_unwind(AssertUnwindSafe(|| v.voxelize())).is_err());
    assert!(v.model.chunks.is_empty());
    v.model.chunk_world_size = 0.5;
    v.simple_voxelize();
    assert_eq!(v.model.chunks.len(), 3);
}

/// Reject an out-of-range sparse chunk key before it can alias a representable cell.
#[test]
fn oversized_sparse_key_is_rejected() {
    use std::panic::{AssertUnwindSafe, catch_unwind};
    for surface in [false, true] {
        let mesh = Obj::read(&b"v 0 0 0\nv 2147483648 0 0\nf 2 2 2\n"[..]).unwrap();
        let mut v = Voxelizer::empty(MaxDepth::new(0), 1.0, mesh, 65536);
        assert!(
            catch_unwind(AssertUnwindSafe(|| if surface {
                v.voxelize()
            } else {
                v.simple_voxelize()
            }))
            .is_err()
        );
        assert!(v.model.chunks.is_empty());
    }
}

/// Progress units must match the power-of-two divisors used at each threshold.
#[test]
fn byte_display_identifies_binary_units() {
    use voxelis_voxelize::ByteSize;
    for (bytes, expected) in [
        (1023, "1023 B"),
        (1536, "1.500 KiB"),
        (1 << 20, "1.000 MiB"),
        (1 << 30, "1.000 GiB"),
    ] {
        assert_eq!(ByteSize(bytes).to_string(), expected);
    }
}

/// Rejecting a later vertex must preserve an existing model and permit a valid retry.
#[test]
fn invalid_late_vertex_preserves_existing_cells() {
    use std::panic::{AssertUnwindSafe, catch_unwind};
    let mut v = Voxelizer::empty(MaxDepth::new(1), 1.0, translated_mesh(), 65536);
    v.simple_voxelize();
    let before = v.model.chunks.len();
    v.mesh = Obj::read(&b"v 0 0 0\nv 10 0 0\nv 2147483648 0 0\nf 2 2 3\n"[..]).unwrap();
    assert!(catch_unwind(AssertUnwindSafe(|| v.simple_voxelize())).is_err());
    assert_eq!(v.model.chunks.len(), before);
    assert_eq!(cell(&v, IVec3::new(10, 0, 0), IVec3::ZERO), None);
    v.mesh = Obj::read(&b"v 0 0 0\nv 10 0 0\nf 2 2 2\n"[..]).unwrap();
    v.simple_voxelize();
    assert_eq!(cell(&v, IVec3::new(10, 0, 0), IVec3::ZERO), Some(1));
}
