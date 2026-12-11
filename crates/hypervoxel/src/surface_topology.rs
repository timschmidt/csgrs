//! Exact voxel-surface topology vocabulary.

use std::collections::{BTreeMap, BTreeSet};

use crate::{ExactVoxelFace, HypervoxelError, HypervoxelResult, VoxelAddress, VoxelFaceSide};

/// Exact lattice vertex of a voxel surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ExactSurfaceVertex {
    /// Voxel-address depth of the lattice coordinate.
    pub depth: u8,
    /// Integer vertex coordinate at `depth`.
    pub xyz: [u64; 3],
}

/// Exact undirected lattice edge of a voxel surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ExactSurfaceEdge {
    /// Lower endpoint in deterministic order.
    pub a: ExactSurfaceVertex,
    /// Upper endpoint in deterministic order.
    pub b: ExactSurfaceVertex,
}

/// Stable identity for an exact voxel face.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ExactSurfaceFaceKey {
    /// Source cell address.
    pub address: VoxelAddress,
    /// Exposed side.
    pub side: VoxelFaceSide,
}

/// Directed link of a lattice vertex. Each face connects two of the six
/// signed axis directions incident at this vertex.
#[derive(Default)]
struct VertexLink {
    /// Outgoing direction following each incoming direction around the incident faces.
    next: [Option<u8>; 6],
}

impl VertexLink {
    /// A closed oriented manifold has one cycle of at least three distinct
    /// directions. An open path, repeated direction or second fan fails.
    fn is_single_cycle(&self) -> bool {
        let degree = self.next.iter().flatten().count();
        let Some(start) = self.next.iter().position(Option::is_some) else {
            return false;
        };
        let mut current = start;
        for visited in 1..=degree {
            let Some(next) = self.next[current] else {
                return false;
            };
            if usize::from(next) == start {
                return visited == degree && degree >= 3;
            }
            current = usize::from(next);
        }
        false
    }
}

/// Map one edge of a unit quad to the signed axis at its initial corner.
/// The corner octants differ by precisely one bit.
fn direction(from: u8, to: u8) -> usize {
    2 * (from ^ to).trailing_zeros() as usize + usize::from(to > from)
}

/// Validate one consistently oriented closed fan at every lattice vertex.
/// All faces must have distinct keys and valid addresses at one common depth.
/// Disconnected closed components are admissible. Return their vertices in key order.
pub(crate) fn validate_surface_topology(
    faces: &[ExactVoxelFace],
) -> HypervoxelResult<Vec<ExactSurfaceVertex>> {
    let Some(common_depth) = faces.first().map(|face| face.address.depth) else {
        return Err(HypervoxelError::InvalidSourceGeometry {
            reason: "surface contains no faces",
        });
    };
    let nonmanifold = || HypervoxelError::InvalidSourceGeometry {
        reason: "surface is open or nonmanifold",
    };
    let mut seen_faces = BTreeSet::new();
    let mut links = BTreeMap::<ExactSurfaceVertex, VertexLink>::new();
    for face in faces {
        if face.address.depth != common_depth {
            return Err(HypervoxelError::InvalidSourceGeometry {
                reason: "surface contains mixed-depth faces",
            });
        }
        VoxelAddress::new(common_depth, face.address.xyz)?;
        if !seen_faces.insert(ExactSurfaceFaceKey {
            address: face.address,
            side: face.side,
        }) {
            return Err(HypervoxelError::InvalidSourceGeometry {
                reason: "surface contains duplicate faces",
            });
        }
        let octants = face.side.corner_octants();
        for (i, vertex) in face_lattice_vertices(face).into_iter().enumerate() {
            let incoming = direction(octants[i], octants[(i + 3) % 4]);
            let outgoing = direction(octants[i], octants[(i + 1) % 4]);
            if links.entry(vertex).or_default().next[incoming]
                .replace(outgoing as u8)
                .is_some()
            {
                return Err(nonmanifold());
            }
        }
    }
    if !links.values().all(VertexLink::is_single_cycle) {
        return Err(nonmanifold());
    }
    Ok(links.into_keys().collect())
}

/// Add unit corner offsets to a validated source address. Octant order is
/// shared with topology and preview to keep face diagonals and identity stable.
pub(crate) fn face_lattice_vertices(face: &ExactVoxelFace) -> [ExactSurfaceVertex; 4] {
    face.side.corner_octants().map(|octant| ExactSurfaceVertex {
        depth: face.address.depth,
        xyz: std::array::from_fn(|axis| face.address.xyz[axis] + u64::from((octant >> axis) & 1)),
    })
}
