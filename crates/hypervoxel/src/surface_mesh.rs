//! Exact voxel-surface triangle mesh handoff.
//!
//! This module is the exact mesh-vocabulary counterpart to the lossy OBJ/quad
//! preview adapters in [`crate::mesh`]. It keeps vertices as lattice vertices
//! and triangles as indexed combinatorial records over exact voxel faces. No
//! primitive-float coordinates are introduced here.
//!
//! Topology is replayable only from retained exact objects and certified
//! predicates. The indexed vertex/triangle vocabulary uses exact grid-lattice
//! coordinates rather than display vertices.

use crate::surface_topology::{face_lattice_vertices, validate_surface_topology};
use crate::{
    ExactSurfaceFaceKey, ExactSurfaceVertex, ExactVoxelFace, HypervoxelError, HypervoxelResult,
};
use rustc_hash::FxHashMap;

/// One exact indexed triangle emitted from a voxel face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExactSurfaceTriangle {
    /// Indices into [`ExactVoxelSurfaceTriangleMesh::vertices`].
    pub vertices: [u32; 3],
    /// Exact voxel face whose quad was split.
    pub source_face: ExactSurfaceFaceKey,
    /// Split triangle ordinal for the source quad, either `0` or `1`.
    pub split: u8,
}

/// Exact indexed triangle mesh over voxel-surface lattice vertices.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExactVoxelSurfaceTriangleMesh {
    /// Exact lattice vertices in deterministic order.
    pub vertices: Vec<ExactSurfaceVertex>,
    /// Exact indexed triangles, two per accepted voxel face.
    pub triangles: Vec<ExactSurfaceTriangle>,
}

/// Builds an exact indexed triangle mesh from audited voxel faces.
///
/// Each exact voxel quad is split on its original diagonal into two outward-wound indexed
/// triangles. The function first validates the surface topology; if the face
/// set is empty, mixed depth, duplicate, open, degenerate, or nonmanifold, it
/// returns an error without emitting triangles. This keeps exact mesh handoff
/// separate from preview mesh repair or display triangulation. Lattice coordinates
/// come from the address and side. The metric cell bounds are unused. Vertex
/// indices must fit in `u32`; triangle pairs follow the supplied face order.
pub fn exact_voxel_surface_triangle_mesh_from_faces(
    faces: &[ExactVoxelFace],
) -> HypervoxelResult<ExactVoxelSurfaceTriangleMesh> {
    let vertices = validate_surface_topology(faces)?;
    u32::try_from(vertices.len() - 1).map_err(|_| HypervoxelError::AddressOverflow)?;
    let vertex_index = vertices
        .iter()
        .enumerate()
        .map(|(index, vertex)| (*vertex, index as u32))
        .collect::<FxHashMap<_, _>>();
    let mut triangles = Vec::with_capacity(faces.len() * 2);
    for face in faces {
        let key = ExactSurfaceFaceKey {
            address: face.address,
            side: face.side,
        };
        let corners = face_lattice_vertices(face);
        let indices = corners.map(|vertex| vertex_index[&vertex]);
        triangles.push(ExactSurfaceTriangle {
            vertices: [indices[0], indices[2], indices[1]],
            source_face: key,
            split: 0,
        });
        triangles.push(ExactSurfaceTriangle {
            vertices: [indices[0], indices[3], indices[2]],
            source_face: key,
            split: 1,
        });
    }

    Ok(ExactVoxelSurfaceTriangleMesh {
        vertices,
        triangles,
    })
}
