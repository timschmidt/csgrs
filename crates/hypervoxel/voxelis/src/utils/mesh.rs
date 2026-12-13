//! Surface extraction from sampled voxel materials using packed occupancy rows.

use std::collections::HashMap;

#[cfg(feature = "trace_greedy_timings")]
use std::time::{Duration, Instant};

use glam::{I64Vec3, IVec3, UVec2, UVec3, Vec3};

use crate::{
    BlockId, Lod, MaxDepth, TraversalDepth, VoxInterner, VoxelTrait,
    spatial::{VoxOpsChunkConfig, VoxOpsChunkLocalContainer, VoxOpsConfig, VoxOpsState},
    utils::common::get_at_depth,
    world::VoxChunk,
};

/// Unit-cube corners in the shared local numbering used by both meshers.
pub const CUBE_VERTS: [Vec3; 8] = [
    Vec3::new(0.0, 1.0, 0.0),
    Vec3::new(1.0, 1.0, 0.0),
    Vec3::new(1.0, 1.0, 1.0),
    Vec3::new(0.0, 1.0, 1.0),
    Vec3::new(0.0, 0.0, 0.0),
    Vec3::new(1.0, 0.0, 0.0),
    Vec3::new(1.0, 0.0, 1.0),
    Vec3::new(0.0, 0.0, 1.0),
];

/// Unit surface normal along positive x.
pub const VEC_RIGHT: Vec3 = Vec3::X;
/// Unit surface normal along negative x.
pub const VEC_LEFT: Vec3 = Vec3::NEG_X;
/// Unit surface normal along positive y.
pub const VEC_UP: Vec3 = Vec3::Y;
/// Unit surface normal along negative y.
pub const VEC_DOWN: Vec3 = Vec3::NEG_Y;
/// Unit surface normal along negative z.
pub const VEC_FORWARD: Vec3 = Vec3::NEG_Z;
/// Unit surface normal along positive z.
pub const VEC_BACK: Vec3 = Vec3::Z;
/// Outward unit normals indexed in top, right, bottom, left, forward and back order.
pub const CUBE_NORMALS: [Vec3; 6] = [VEC_UP, VEC_RIGHT, VEC_DOWN, VEC_LEFT, VEC_FORWARD, VEC_BACK];

/// Unit-cube corners for the positive YZ face in the vertex order expected by `add_quad`.
pub const VERTS_YZ_POS: [usize; 4] = [2, 5, 6, 1];
/// Unit-cube corners for the negative YZ face in the vertex order expected by `add_quad`.
pub const VERTS_YZ_NEG: [usize; 4] = [0, 7, 4, 3];
/// Unit-cube corners for the positive XZ face in the vertex order expected by `add_quad`.
pub const VERTS_XZ_POS: [usize; 4] = [0, 2, 3, 1];
/// Unit-cube corners for the negative XZ face in the vertex order expected by `add_quad`.
pub const VERTS_XZ_NEG: [usize; 4] = [7, 5, 4, 6];
/// Unit-cube corners for the positive XY face in the vertex order expected by `add_quad`.
pub const VERTS_XY_POS: [usize; 4] = [3, 6, 7, 2];
/// Unit-cube corners for the negative XY face in the vertex order expected by `add_quad`.
pub const VERTS_XY_NEG: [usize; 4] = [1, 4, 5, 0];
/// Map the slice’s column, row and depth coordinates (z, y and x) to world x/y/z.
pub const IJK_YZ: [usize; 3] = [2, 1, 0];
/// Map the slice’s column, row and depth coordinates (x, z and y) to world x/y/z.
pub const IJK_XZ: [usize; 3] = [0, 2, 1];
/// Map the slice’s column, row and depth coordinates (x, y and z) to world x/y/z.
pub const IJK_XY: [usize; 3] = [0, 1, 2];
/// Index of the positive YZ face normal in `CUBE_NORMALS`.
pub const NORMAL_YZ_POS: usize = 1;
/// Index of the negative YZ face normal in `CUBE_NORMALS`.
pub const NORMAL_YZ_NEG: usize = 3;
/// Index of the positive XZ face normal in `CUBE_NORMALS`.
pub const NORMAL_XZ_POS: usize = 0;
/// Index of the negative XZ face normal in `CUBE_NORMALS`.
pub const NORMAL_XZ_NEG: usize = 2;
/// Index of the positive XY face normal in `CUBE_NORMALS`.
pub const NORMAL_XY_POS: usize = 5;
/// Index of the negative XY face normal in `CUBE_NORMALS`.
pub const NORMAL_XY_NEG: usize = 4;

/// One occupancy word spans up to 64 voxel positions.
pub const MAX_VOXELS_PER_AXIS: usize = 64;
/// Number of occupancy words in one projected stack of rows.
pub const PLANE_SIZE: usize = MAX_VOXELS_PER_AXIS * MAX_VOXELS_PER_AXIS;
/// Word count for all three projections of a single material or the global occupancy.
pub const PLANE_SIZE_ALL_AXES: usize = PLANE_SIZE * 3;
/// Cell capacity of one full 64-cubed meshing grid.
pub const VOLUME_SIZE: usize = PLANE_SIZE * MAX_VOXELS_PER_AXIS;

/// Outside neighbor face, in the storage order of the six external mask blocks.
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub enum ExternalPlane {
    /// Neighbor outside the positive YZ face.
    YZPos,
    /// Neighbor outside the negative YZ face.
    YZNeg,
    /// Neighbor outside the positive XZ face.
    XZPos,
    /// Neighbor outside the negative XZ face.
    XZNeg,
    /// Neighbor outside the positive XY face.
    XYPos,
    /// Neighbor outside the negative XY face.
    XYNeg,
}

/// First word of the YZ projection within a three-projection buffer.
pub const PLANE_YZ_OFFSET: usize = 0;
/// First word of the XZ projection within a three-projection buffer.
pub const PLANE_XZ_OFFSET: usize = PLANE_SIZE;
/// First word of the XY projection within a three-projection buffer.
pub const PLANE_XY_OFFSET: usize = PLANE_SIZE * 2;

/// Indices linking a projection’s interior rows to its two exterior masks.
struct PlaneData {
    /// Projection whose depth axis is perpendicular to the face.
    pub plane: Plane,
    /// Starting word of this projection in the occupancy buffer.
    pub offset: usize,
    /// First of the two active masks for projected rows and columns.
    pub global_active_idx: usize,
    /// Neighbor beyond the largest depth coordinate.
    pub pos: ExternalPlane,
    /// Neighbor before depth zero.
    pub neg: ExternalPlane,
}

/// Projection descriptors in YZ, XZ and XY traversal order.
const PLANES: [PlaneData; 3] = [
    PlaneData {
        plane: Plane::YZ,
        offset: PLANE_YZ_OFFSET,
        global_active_idx: 0,
        pos: ExternalPlane::YZPos,
        neg: ExternalPlane::YZNeg,
    },
    PlaneData {
        plane: Plane::XZ,
        offset: PLANE_XZ_OFFSET,
        global_active_idx: 2,
        pos: ExternalPlane::XZPos,
        neg: ExternalPlane::XZNeg,
    },
    PlaneData {
        plane: Plane::XY,
        offset: PLANE_XY_OFFSET,
        global_active_idx: 4,
        pos: ExternalPlane::XYPos,
        neg: ExternalPlane::XYNeg,
    },
];

/// Sign of the outward normal along a projection’s depth axis.
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub enum Dir {
    /// Toward increasing depth coordinates.
    Pos,
    /// Toward decreasing depth coordinates.
    Neg,
}

/// Coordinate plane defining the columns, rows and perpendicular depth of an occupancy scan.
#[derive(Debug, PartialEq, Eq, Copy, Clone)]
pub enum Plane {
    /// x columns, y rows and z depth.
    XY,
    /// x columns, z rows and y depth.
    XZ,
    /// z columns, y rows and x depth.
    YZ,
}

/// Set of active coordinates and its half-open scan range on one 64-cell axis.
pub struct AxisOccupancy {
    /// One set bit for each active coordinate.
    pub active: u64,
    /// First active coordinate, or zero for an empty mask.
    pub min: usize,
    /// One past the last active coordinate, or zero for an empty mask.
    pub max: usize,
}

impl AxisOccupancy {
    /// Compute inclusive lower and exclusive upper scan bounds from the set bits.
    pub fn new(active: u64) -> Self {
        if active == 0 {
            Self {
                active,
                min: 0,
                max: 0,
            }
        } else {
            let min = active.trailing_zeros() as usize;
            let max = (64 - active.leading_zeros()) as usize;

            Self { active, min, max }
        }
    }
}

/// A projected material’s remaining face masks and loop bounds for one normal direction.
struct DirectionData<'a> {
    /// Orientation of the selected faces.
    dir: Dir,
    /// One perpendicular-depth mask per projected row and column.
    masks: &'a [u64],
    /// Number of unit faces to account for during rectangle extraction.
    total: usize,
    /// Rows containing at least one exposed material face.
    active_row: AxisOccupancy,
    /// Columns containing at least one exposed material face.
    active_col: AxisOccupancy,
    /// Depth slices containing at least one exposed material face.
    active_depth: AxisOccupancy,
}

/// Append-only triangle arrays for binary32 voxel display geometry. Each emitted quad owns four
/// vertex slots.
#[derive(Default)]
pub struct MeshData {
    /// World-space positions in quad insertion order.
    pub vertices: Vec<Vec3>,
    /// One axis-aligned face normal per emitted vertex when populated by the meshers.
    pub normals: Vec<Vec3>,
    /// Triangle triples indexing the position and normal arrays.
    pub indices: Vec<u32>,
}

/// Optional wall-clock observations of build and extraction stages. Phase accumulators can
/// include several planes.
#[cfg(feature = "trace_greedy_timings")]
#[derive(Default, Debug)]
pub struct GreedyTimings {
    /// Time to construct the zeroed occupancy builder.
    pub builder_default: Duration,
    /// Time to mark the requested outside planes.
    pub filling_external: Duration,
    /// Elapsed time of the most recent interior tree-to-mask traversal.
    pub generate_occupancy_masks: Duration,
    /// Time to finalize and align the material masks.
    pub build_occupancy_masks: Duration,
    /// Time to test whether a filled grid is completely surrounded.
    pub enclosed: Duration,
    /// Time to prepare depth limits and temporary face-mask arrays.
    pub prep: Duration,
    /// Cumulative time reducing global occupancy to oriented exposed faces.
    pub phase_1: Duration,
    /// Reserved stage duration included in the reported sum.
    pub phase_2: Duration,
    /// Cumulative time classifying faces by material and emitting greedy rectangles.
    pub phase_3: Duration,
    /// Caller-recorded time constructing an engine mesh.
    pub bevy_mesh: Duration,
    /// Caller-recorded time for mesh-array generation.
    pub total_mesh_arrays: Duration,
    /// Sum last computed by the timing collector.
    pub total: Duration,
}

/// One 64 by 64 neighbor face, packed as one word per row.
pub type ExternalOccupancyMasks = [u64; MAX_VOXELS_PER_AXIS];

/// Completed projections consumed by greedy surface extraction. Material masks use the order of
/// the sorted material list.
pub struct OccupancyData {
    /// Three packed projections of occupied cells across all materials.
    pub global: Vec<u64>,
    /// Row and column scan bounds for YZ, XZ and XY in that order.
    pub global_active: [AxisOccupancy; 6],
    /// Six neighbor faces in external-plane order, each stored as 64 rows.
    pub external: Vec<u64>,
    /// Caller-provided side flags copied from the builder. The mesher reads the external mask
    /// words directly.
    pub external_exists: [bool; 6],
    /// One three-projection array per sorted material entry.
    pub per_material: Vec<Vec<u64>>,
    /// Material IDs in ascending order, paired with the accumulated cell counts.
    pub materials: Vec<(usize, usize)>,
}

/// Accumulate disjoint chunk tiles and outside neighbors into a single 64-cubed grid before
/// meshing.
pub struct OccupancyDataBuilder {
    /// Global occupancy masks for all axes.
    pub global: Vec<u64>,
    /// Active row and column bits for YZ, XZ and XY respectively.
    pub global_active: [u64; 6],
    /// Neighbor rows in ExternalPlane order, with 64 words per face.
    pub external: Vec<u64>,
    /// Caller-owned side flags carried into the completed data.
    pub external_exists: [bool; 6],
    /// Per material occupancy masks for each axis.
    pub per_material: HashMap<usize, Vec<u64>>,
    /// Materials with their counts.
    pub materials: HashMap<usize, usize>,
}

impl MeshData {
    /// Reset all geometry lengths while retaining their allocated capacities.
    pub fn clear(&mut self) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("MeshData::clear");

        self.vertices.clear();
        self.normals.clear();
        self.indices.clear();
    }
}

/// Placement, orientation and row bounds for a single plane of exposed faces.
struct SliceData {
    /// World position of the meshing grid origin.
    global_offset: Vec3,
    /// World edge length of a single cell.
    voxel_size: f32,
    /// Inclusive first active row.
    min_row: usize,
    /// Exclusive limit of the active row range.
    max_row: usize,
    /// Projection used to permute rectangle coordinates into world axes.
    plane: Plane,
    /// Outward orientation used to choose quad corners and their shared normal.
    dir: Dir,
}

#[cfg(feature = "trace_greedy_timings")]
impl GreedyTimings {
    /// Zero every recorded duration, including the combined total.
    pub fn reset(&mut self) {
        self.builder_default = Duration::ZERO;
        self.filling_external = Duration::ZERO;
        self.generate_occupancy_masks = Duration::ZERO;
        self.build_occupancy_masks = Duration::ZERO;
        self.enclosed = Duration::ZERO;
        self.prep = Duration::ZERO;
        self.phase_1 = Duration::ZERO;
        self.phase_2 = Duration::ZERO;
        self.phase_3 = Duration::ZERO;
        self.bevy_mesh = Duration::ZERO;
        self.total_mesh_arrays = Duration::ZERO;
        self.total = Duration::ZERO;
    }

    /// Set total to the sum of all stage fields, including any caller-supplied timing.
    pub fn sum(&mut self) {
        self.total = self.builder_default
            + self.filling_external
            + self.generate_occupancy_masks
            + self.build_occupancy_masks
            + self.enclosed
            + self.prep
            + self.phase_1
            + self.phase_2
            + self.phase_3
            + self.bevy_mesh
            + self.total_mesh_arrays;
    }
}

impl Default for OccupancyDataBuilder {
    /// Allocate zeroed global and external rows. Material projections are allocated on first use.
    fn default() -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("OccupancyDataBuilder::default");

        Self {
            global: vec![0u64; PLANE_SIZE_ALL_AXES],
            global_active: [0u64; 6],
            external: vec![0u64; MAX_VOXELS_PER_AXIS * 6],
            external_exists: [false; 6],
            per_material: HashMap::new(),
            materials: HashMap::new(),
        }
    }
}

impl OccupancyDataBuilder {
    /// Consume the builder, ordering materials by numeric ID and aligning their mask arrays
    /// with that order. An inconsistent public material map can panic.
    pub fn build(mut self) -> OccupancyData {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("OccupancyDataBuilder::build");

        let mut materials = self.materials.into_iter().collect::<Vec<_>>();
        materials.sort_by_key(|entry| entry.0);

        let mut per_material = Vec::with_capacity(materials.len());

        for (material_id, _) in &materials {
            per_material.push(self.per_material.remove(material_id).unwrap());
        }

        OccupancyData {
            global: self.global,
            global_active: self.global_active.map(AxisOccupancy::new),
            external: self.external,
            external_exists: self.external_exists,
            per_material,
            materials,
        }
    }

    /// Mark all 64 by 64 positions on this outside face as occupied.
    pub fn fill_external_side(&mut self, external_plane: ExternalPlane) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("OccupancyDataBuilder::fill_external_side");

        let start = external_plane as usize * MAX_VOXELS_PER_AXIS;
        let end = start + MAX_VOXELS_PER_AXIS;
        self.external[start..end].fill(u64::MAX);
    }

    /// Clear all neighbor occupancy bits on this face.
    pub fn clear_external_side(&mut self, external_plane: ExternalPlane) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("OccupancyDataBuilder::clear_external_side");

        let start = external_plane as usize * MAX_VOXELS_PER_AXIS;
        let end = start + MAX_VOXELS_PER_AXIS;
        self.external[start..end].fill(0);
    }
}

/// Resolve a neighbor face into its projected plane and outward sign.
#[inline(always)]
pub const fn extract_plane_dir(external_plane: ExternalPlane) -> (Plane, Dir) {
    match external_plane {
        ExternalPlane::YZPos => (Plane::YZ, Dir::Pos),
        ExternalPlane::YZNeg => (Plane::YZ, Dir::Neg),
        ExternalPlane::XZPos => (Plane::XZ, Dir::Pos),
        ExternalPlane::XZNeg => (Plane::XZ, Dir::Neg),
        ExternalPlane::XYPos => (Plane::XY, Dir::Pos),
        ExternalPlane::XYNeg => (Plane::XY, Dir::Neg),
    }
}

/// OR the facing layer of a neighbor into an exterior plane. The offset is in projected columns
/// and rows. The whole square of side `2^max_depth` must fit within 64 by 64 or the call panics
/// before writing.
pub fn generate_external_occupancy_mask<T: VoxelTrait>(
    interner: &VoxInterner<T>,
    builder: &mut OccupancyDataBuilder,
    root_id: &BlockId,
    max_depth: MaxDepth,
    external_plane: ExternalPlane,
    offset: UVec2,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_external_occupancy_mask");

    let max_depth = max_depth.max();
    let voxels_per_axis = 1 << max_depth;

    assert!(
        offset.max_element() <= (MAX_VOXELS_PER_AXIS - voxels_per_axis) as u32,
        "external occupancy tile exceeds the 64 by 64 face"
    );
    let start_col = offset.x as usize;
    let start_row = offset.y as usize;

    let (plane, dir) = extract_plane_dir(external_plane);

    let offset_start = external_plane as usize * MAX_VOXELS_PER_AXIS;
    let offset_end = offset_start + MAX_VOXELS_PER_AXIS;

    let external_plane = &mut builder.external[offset_start..offset_end];

    let depth = TraversalDepth::new(0, max_depth);

    let pos_vox = match dir {
        Dir::Pos => 0,
        Dir::Neg => (voxels_per_axis - 1) as i32,
    };

    if !root_id.is_empty() {
        if root_id.is_branch() {
            let mut pos = IVec3::default();

            match plane {
                Plane::YZ => {
                    pos.x = pos_vox;

                    for y in 0..voxels_per_axis {
                        pos.y = y as i32;
                        let row = start_row + y;

                        for z in 0..voxels_per_axis {
                            pos.z = z as i32;

                            if get_at_depth(interner, *root_id, &pos, &depth).is_some() {
                                external_plane[row] |= 1u64 << (start_col + z);
                            }
                        }
                    }
                }
                Plane::XZ => {
                    pos.y = pos_vox;

                    for z in 0..voxels_per_axis {
                        pos.z = z as i32;
                        let row = start_row + z;

                        for x in 0..voxels_per_axis {
                            pos.x = x as i32;

                            if get_at_depth(interner, *root_id, &pos, &depth).is_some() {
                                external_plane[row] |= 1u64 << (start_col + x);
                            }
                        }
                    }
                }
                Plane::XY => {
                    pos.z = pos_vox;

                    for y in 0..voxels_per_axis {
                        pos.y = y as i32;
                        let row = start_row + y;

                        for x in 0..voxels_per_axis {
                            pos.x = x as i32;

                            if get_at_depth(interner, *root_id, &pos, &depth).is_some() {
                                external_plane[row] |= 1u64 << (start_col + x);
                            }
                        }
                    }
                }
            }
        } else {
            let bit_mask = if voxels_per_axis == 64 {
                u64::MAX
            } else {
                ((1u64 << voxels_per_axis) - 1) << start_col
            };

            for r in 0..voxels_per_axis {
                let row = start_row + r;
                external_plane[row] |= bit_mask;
            }
        }
    }
}

/// OR one in-bounds uniform cube into all projections and count its volume toward the material.
/// A full-width cube fills every mask word.
fn fill_masks_for_region(
    builder: &mut OccupancyDataBuilder,
    region_offset: UVec3,
    side: u32,
    material_id: usize,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("fill_masks_for_region");

    let side = side as usize;
    let volume = side * side * side;

    builder
        .materials
        .entry(material_id)
        .and_modify(|count| *count += volume)
        .or_insert(volume);

    if side != MAX_VOXELS_PER_AXIS {
        let occupancy_per_axis = builder
            .per_material
            .entry(material_id)
            .or_insert_with(|| vec![0; PLANE_SIZE_ALL_AXES]);

        let run_mask = (1u64 << side) - 1;

        let start_x = region_offset.x as usize;
        let x_mask = run_mask << start_x;

        let start_y = region_offset.y as usize;
        let y_mask = run_mask << start_y;

        let start_z = region_offset.z as usize;
        let z_mask = run_mask << start_z;

        // YZ masks
        builder.global_active[0] |= y_mask; // rows
        builder.global_active[1] |= z_mask; // cols

        // XZ masks
        builder.global_active[2] |= z_mask; // rows
        builder.global_active[3] |= x_mask; // cols

        // XY masks
        builder.global_active[4] |= y_mask; // rows
        builder.global_active[5] |= x_mask; // cols

        for i in 0..side {
            let z = start_z + i;
            let y = start_y + i;

            let index_base_y = PLANE_XZ_OFFSET + z * MAX_VOXELS_PER_AXIS + start_x;
            let index_base_z = PLANE_XY_OFFSET + y * MAX_VOXELS_PER_AXIS + start_x;
            let index_base_x = PLANE_YZ_OFFSET + y * MAX_VOXELS_PER_AXIS + start_z;

            for j in 0..side {
                let index_y = index_base_y + j;
                builder.global[index_y] |= y_mask;
                occupancy_per_axis[index_y] |= y_mask;

                let index_z = index_base_z + j;
                builder.global[index_z] |= z_mask;
                occupancy_per_axis[index_z] |= z_mask;

                let index_x = index_base_x + j;
                builder.global[index_x] |= x_mask;
                occupancy_per_axis[index_x] |= x_mask;
            }
        }
    } else {
        use std::collections::hash_map::Entry;

        match builder.per_material.entry(material_id) {
            Entry::Occupied(mut e) => {
                e.get_mut().fill(u64::MAX);
            }
            Entry::Vacant(e) => {
                e.insert(vec![u64::MAX; PLANE_SIZE_ALL_AXES]);
            }
        }

        builder.global.fill(u64::MAX);

        // YZ masks
        builder.global_active[0] = u64::MAX; // rows
        builder.global_active[1] = u64::MAX; // cols

        // ZX masks
        builder.global_active[2] = u64::MAX; // rows
        builder.global_active[3] = u64::MAX; // cols

        // YX masks
        builder.global_active[4] = u64::MAX; // rows
        builder.global_active[5] = u64::MAX; // cols
    }
}

/// Add a live root at the supplied cell offset, filling uniform subcubes and using cached
/// branch material at the depth limit. The entire tile must fit in the 64-cubed builder or the
/// call panics before writing. Use disjoint tiles so material counts and ownership remain
/// consistent.
pub fn generate_occupancy_masks<T: VoxelTrait>(
    interner: &VoxInterner<T>,
    builder: &mut OccupancyDataBuilder,
    root_id: &BlockId,
    max_depth: MaxDepth,
    offset: UVec3,
    #[cfg(feature = "trace_greedy_timings")] timings: &mut GreedyTimings,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_occupancy_masks");

    #[cfg(feature = "trace_greedy_timings")]
    let now = std::time::Instant::now();

    let side = 1_u32 << max_depth.max();
    assert!(
        offset.max_element() <= MAX_VOXELS_PER_AXIS as u32 - side,
        "occupancy tile exceeds the 64 cubed volume"
    );
    if root_id.is_empty() {
        #[cfg(feature = "trace_greedy_timings")]
        {
            timings.generate_occupancy_masks = now.elapsed();
        }

        return;
    }

    let default_t = T::default();

    let max_depth = max_depth.max() as u32;

    if !root_id.is_branch() {
        let value = *interner.get_value(root_id);
        if value != default_t {
            let material_id = value.material_id();
            fill_masks_for_region(builder, offset, side, material_id);
        }

        #[cfg(feature = "trace_greedy_timings")]
        {
            timings.generate_occupancy_masks = now.elapsed();
        }

        return;
    }

    let mut stack: Vec<(BlockId, UVec3, u32)> = Vec::with_capacity(64);
    stack.push((*root_id, UVec3::ZERO, 0));

    while let Some((node_id, pos, depth)) = stack.pop() {
        if node_id.is_branch() && (depth < max_depth) {
            let child_cube_half_side = 1 << (max_depth - depth - 1);
            let childs = interner.get_children_ref(&node_id);
            for i in (0..8).rev() {
                // SAFETY: `Children` is an eight-element array and this loop
                // restricts `i` to `0..8`.
                let child_id = unsafe { childs.get_unchecked(i) };

                let i = i as u32;

                if !child_id.is_empty() {
                    let x = (i & 1) * child_cube_half_side;
                    let y = ((i & 2) >> 1) * child_cube_half_side;
                    let z = ((i & 4) >> 2) * child_cube_half_side;
                    let offset = UVec3::new(x, y, z);
                    let pos = pos + offset;
                    let depth = depth + 1;

                    stack.push((*child_id, pos, depth));
                }
            }
        } else {
            let value = *interner.get_value(&node_id);
            if value != default_t {
                let cube_side = 1 << (max_depth - depth);
                let global_pos = offset + pos;
                let material_id = value.material_id();
                fill_masks_for_region(builder, global_pos, cube_side, material_id);
            }
        }
    }

    #[cfg(feature = "trace_greedy_timings")]
    {
        timings.generate_occupancy_masks = now.elapsed();
    }
}

/// Append greedy quads for exposed occupied cells, grouping faces by material.
/// The grid starts at zero and its positive neighbor planes lie just beyond
/// cell `2^max_depth - 1`. Supply the depth of the assembled grid when several
/// smaller chunks share its masks. Neighbor masks clip only boundary faces.
/// Output positions use the supplied world offset and uniform voxel size.
pub fn generate_greedy_mesh_arrays(
    occupancy_data: &OccupancyData,
    mesh_data: &mut MeshData,
    max_depth: MaxDepth,
    offset: Vec3,
    voxel_size: f32,
    #[cfg(feature = "trace_greedy_timings")] timings: &mut GreedyTimings,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_greedy_mesh_arrays");

    #[cfg(feature = "trace_greedy_timings")]
    let now = std::time::Instant::now();

    // One complete stack of YZ masks covers every interior voxel. Checking only
    // the six neighbors would also discard surfaces of internal cavities.
    let enclosed = (1 << max_depth.as_usize()) == MAX_VOXELS_PER_AXIS
        && occupancy_data.external.iter().all(|&mask| mask == u64::MAX)
        && occupancy_data.global[..PLANE_SIZE]
            .iter()
            .all(|&mask| mask == u64::MAX);

    #[cfg(feature = "trace_greedy_timings")]
    {
        timings.enclosed = now.elapsed();
    }

    if enclosed {
        return;
    }

    #[cfg(feature = "trace_greedy_timings")]
    let now = std::time::Instant::now();

    let materials_len = occupancy_data.materials.len();

    let max_depth = max_depth.as_usize();
    let max_voxels_per_axis = 1 << max_depth;
    let max_voxels_per_axis_min_one = max_voxels_per_axis - 1;

    let mut global_face_masks_pos = [const { 0u64 }; PLANE_SIZE];
    let mut global_face_masks_neg = [const { 0u64 }; PLANE_SIZE];
    let mut material_face_masks_pos = [0; PLANE_SIZE];
    let mut material_face_masks_neg = [0; PLANE_SIZE];

    #[cfg(feature = "trace_greedy_timings")]
    {
        timings.prep = now.elapsed();
    }

    // Process each global plane once before splitting its faces by material.
    for plane_data in &PLANES {
        let external_pos_start = plane_data.pos as usize * MAX_VOXELS_PER_AXIS;
        let external_pos_end = external_pos_start + MAX_VOXELS_PER_AXIS;
        let external_pos = &occupancy_data.external[external_pos_start..external_pos_end];

        let external_neg_start = plane_data.neg as usize * MAX_VOXELS_PER_AXIS;
        let external_neg_end = external_neg_start + MAX_VOXELS_PER_AXIS;
        let external_neg = &occupancy_data.external[external_neg_start..external_neg_end];

        let global_active_rows = &occupancy_data.global_active[plane_data.global_active_idx];
        let global_active_cols = &occupancy_data.global_active[plane_data.global_active_idx + 1];

        let min_row = global_active_rows.min;
        let max_row = global_active_rows.max;

        let min_col = global_active_cols.min;
        let max_col = global_active_cols.max;

        #[cfg(feature = "trace_greedy_timings")]
        let now = Instant::now();

        // Find exposed faces in the plane's global occupancy masks.
        for row in min_row..max_row {
            if ((global_active_rows.active >> row) & 1) == 0 {
                continue;
            }

            let base_idx = row * MAX_VOXELS_PER_AXIS;

            for col in min_col..max_col {
                if ((global_active_cols.active >> col) & 1) == 0 {
                    continue;
                }

                let idx = base_idx + col;

                let mask = occupancy_data.global[plane_data.offset + idx];

                // A face begins where an occupied run meets an empty bit.
                let mut global_mask_pos = !(mask >> 1) & mask; // +AXIS faces
                let mut global_mask_neg = !(mask << 1) & mask; // -AXIS faces

                // Remove faces covered by a neighboring chunk.
                global_mask_pos &=
                    !(((external_pos[row] >> col) & 1) << max_voxels_per_axis_min_one);
                global_mask_neg &= !((external_neg[row] >> col) & 1);

                global_face_masks_pos[idx] = global_mask_pos;
                global_face_masks_neg[idx] = global_mask_neg;
            }
        }

        #[cfg(feature = "trace_greedy_timings")]
        {
            timings.phase_1 += now.elapsed();
        }

        #[cfg(feature = "trace_greedy_timings")]
        let now = Instant::now();

        // Generate greedy faces for each material and plane direction.
        for material_idx in 0..materials_len {
            let occupancy_per_material = &occupancy_data.per_material[material_idx];

            let mut active_row_pos = 0;
            let mut active_col_pos = 0;
            let mut active_depth_pos = 0;
            let mut material_count_opt_pos = 0;

            let mut active_row_neg = 0;
            let mut active_col_neg = 0;
            let mut active_depth_neg = 0;
            let mut material_count_opt_neg = 0;

            // Intersect per-material occupancy with the exposed global faces.
            for row in min_row..max_row {
                let base_idx = row * MAX_VOXELS_PER_AXIS;

                for col in min_col..max_col {
                    let idx = base_idx + col;

                    // A material may occupy only the interior of a global run:
                    // material 00011100, occupancy 00111100, +edge 00100000,
                    // -edge 00000100.
                    let mask = occupancy_per_material[plane_data.offset + idx];

                    // Retain positive faces only where this material owns the
                    // global run boundary.
                    let material_mask_pos = mask & global_face_masks_pos[idx];
                    active_depth_pos |= material_mask_pos;

                    material_face_masks_pos[idx] = material_mask_pos;

                    material_count_opt_pos += material_mask_pos.count_ones() as usize;

                    let mask_pos_active = (material_mask_pos != 0) as u64;
                    active_row_pos |= mask_pos_active << row;
                    active_col_pos |= mask_pos_active << col;

                    // Retain negative faces only where this material owns the
                    // global run boundary.
                    let material_mask_neg = mask & global_face_masks_neg[idx];
                    active_depth_neg |= material_mask_neg;

                    material_face_masks_neg[idx] = material_mask_neg;

                    material_count_opt_neg += material_mask_neg.count_ones() as usize;

                    let mask_neg_active = (material_mask_neg != 0) as u64;
                    active_row_neg |= mask_neg_active << row;
                    active_col_neg |= mask_neg_active << col;
                }
            }

            if material_count_opt_pos == 0 && material_count_opt_neg == 0 {
                continue;
            }

            let active_depth_pos = AxisOccupancy::new(active_depth_pos);
            let active_row_pos = AxisOccupancy::new(active_row_pos);
            let active_col_pos = AxisOccupancy::new(active_col_pos);
            let active_depth_neg = AxisOccupancy::new(active_depth_neg);
            let active_row_neg = AxisOccupancy::new(active_row_neg);
            let active_col_neg = AxisOccupancy::new(active_col_neg);

            let dirs_data = [
                DirectionData {
                    dir: Dir::Pos,
                    masks: &material_face_masks_pos,
                    total: material_count_opt_pos,
                    active_row: active_row_pos,
                    active_col: active_col_pos,
                    active_depth: active_depth_pos,
                },
                DirectionData {
                    dir: Dir::Neg,
                    masks: &material_face_masks_neg,
                    total: material_count_opt_neg,
                    active_row: active_row_neg,
                    active_col: active_col_neg,
                    active_depth: active_depth_neg,
                },
            ];

            for dir_data in &dirs_data {
                if dir_data.total == 0 {
                    continue;
                }

                let masks = dir_data.masks;

                let mut faces_left = dir_data.total;

                let slice_data = SliceData {
                    global_offset: offset,
                    voxel_size,
                    min_row: dir_data.active_row.min,
                    max_row: dir_data.active_row.max,
                    plane: plane_data.plane,
                    dir: dir_data.dir,
                };

                for slice in dir_data.active_depth.min..dir_data.active_depth.max {
                    if (dir_data.active_depth.active >> slice) & 1 == 0 {
                        continue;
                    }

                    let current_faces_left = faces_left;

                    let mut faces = [const { 0u64 }; MAX_VOXELS_PER_AXIS];

                    for row in dir_data.active_row.min..dir_data.active_row.max {
                        if ((dir_data.active_row.active >> row) & 1) == 0 {
                            continue;
                        }

                        let base_idx = row * MAX_VOXELS_PER_AXIS;
                        for col in dir_data.active_col.min..dir_data.active_col.max {
                            if ((dir_data.active_col.active >> col) & 1) == 0 {
                                continue;
                            }

                            let idx = base_idx + col;
                            if ((masks[idx] >> slice) & 1) != 0 {
                                faces[row] |= 1 << col;
                                faces_left -= 1;
                            }
                        }
                    }

                    let faces_total = current_faces_left - faces_left;

                    generate_greedy_faces_for_slice(
                        mesh_data,
                        &slice_data,
                        slice as f32,
                        faces_total,
                        &faces,
                    );

                    if faces_left == 0 {
                        break;
                    }
                }
            }
        }

        #[cfg(feature = "trace_greedy_timings")]
        {
            timings.phase_3 += now.elapsed();
        }
    }
}

/// Merge runs of unused face bits into aligned rectangles, extending each run through
/// consecutive rows before emitting its quad.
#[inline(never)]
fn generate_greedy_faces_for_slice(
    mesh_data: &mut MeshData,
    slice_data: &SliceData,
    slice: f32,
    faces_total: usize,
    faces: &[u64; MAX_VOXELS_PER_AXIS],
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_greedy_faces_for_slice");

    let mut faces_left = faces_total;

    let mut used = [const { 0u64 }; MAX_VOXELS_PER_AXIS];

    'main: for start_row in slice_data.min_row..slice_data.max_row {
        let mut available = faces[start_row] & !used[start_row];

        while available != 0 {
            let start_col = available.trailing_zeros() as usize;
            let width_mask = find_contiguous_bits(available, start_col);
            let width = width_mask.count_ones() as usize;

            let mut height = 1;

            for row in start_row + 1..slice_data.max_row {
                let row_mask = faces[row] & !used[row];
                if (row_mask & width_mask) == width_mask {
                    height += 1;
                    used[row] |= width_mask;
                } else {
                    break;
                }
            }

            let ijk_scale = [
                slice_data.voxel_size * width as f32,
                slice_data.voxel_size * height as f32,
                slice_data.voxel_size,
            ];
            let ijk_offset = [
                slice_data.voxel_size * start_col as f32,
                slice_data.voxel_size * start_row as f32,
                slice_data.voxel_size * slice,
            ];

            let (v_ids, ijk_ids, normal_id) = match (slice_data.plane, slice_data.dir) {
                (Plane::YZ, Dir::Pos) => (VERTS_YZ_POS, IJK_YZ, NORMAL_YZ_POS),
                (Plane::YZ, Dir::Neg) => (VERTS_YZ_NEG, IJK_YZ, NORMAL_YZ_NEG),
                (Plane::XZ, Dir::Pos) => (VERTS_XZ_POS, IJK_XZ, NORMAL_XZ_POS),
                (Plane::XZ, Dir::Neg) => (VERTS_XZ_NEG, IJK_XZ, NORMAL_XZ_NEG),
                (Plane::XY, Dir::Pos) => (VERTS_XY_POS, IJK_XY, NORMAL_XY_POS),
                (Plane::XY, Dir::Neg) => (VERTS_XY_NEG, IJK_XY, NORMAL_XY_NEG),
            };

            let scale = Vec3::new(
                ijk_scale[ijk_ids[0]],
                ijk_scale[ijk_ids[1]],
                ijk_scale[ijk_ids[2]],
            );
            let offset = Vec3::new(
                ijk_offset[ijk_ids[0]],
                ijk_offset[ijk_ids[1]],
                ijk_offset[ijk_ids[2]],
            );

            let v0 = CUBE_VERTS[v_ids[0]] * scale + offset + slice_data.global_offset;
            let v1 = CUBE_VERTS[v_ids[1]] * scale + offset + slice_data.global_offset;
            let v2 = CUBE_VERTS[v_ids[2]] * scale + offset + slice_data.global_offset;
            let v3 = CUBE_VERTS[v_ids[3]] * scale + offset + slice_data.global_offset;

            add_quad(mesh_data, [v0, v1, v2, v3], &CUBE_NORMALS[normal_id]);

            used[start_row] |= width_mask;
            available &= !width_mask;
            faces_left -= width * height;

            if faces_left == 0 {
                break 'main;
            }
        }
    }
}

/// Append four positions and copies of the supplied normal. Corners 0 and 1 form the shared
/// diagonal. Panics before appending if any new index exceeds u32.
#[inline(always)]
pub fn add_quad(mesh_data: &mut MeshData, quad: [Vec3; 4], normal: &Vec3) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("add_quad");

    let indices = quad_indices(mesh_data.vertices.len());
    mesh_data.vertices.extend(quad);
    mesh_data.normals.extend([normal, normal, normal, normal]);
    mesh_data.indices.extend(indices);
}

/// Compute both triangles before appending any vertex. All four new slots
/// must be addressable in the output index format.
fn quad_indices(first: usize) -> [u32; 6] {
    assert!(
        first <= (u32::MAX - 3) as usize,
        "quad vertex indices exceed u32"
    );
    let base = first as u32;
    [base + 2, base + 1, base, base + 3, base, base + 1]
}

/// Select the consecutive run of ones starting at a set bit below 64, preserving its original
/// bit positions.
#[inline(always)]
const fn find_contiguous_bits(mask: u64, start: usize) -> u64 {
    // A full row is the maximal 64-bit run.
    if mask == u64::MAX {
        return !0u64 << start;
    }

    // Count consecutive occupied bits from the first set bit.
    let shifted = mask >> start;
    let inverted = !shifted;
    let first_zero = inverted.trailing_zeros() as u64;

    // Isolate that run.
    ((1u64 << first_zero) - 1) << start
}

/// Tile local chunks at the requested LOD into 64-cubed grids, sampling adjacent chunks across
/// tile faces. Mesh offsets are relative to the container’s local grid origin. Missing chunks
/// contribute no occupancy.
pub fn generate_greedy_mesh_arrays_stride<
    T: VoxelTrait,
    C: VoxOpsChunkLocalContainer<T> + VoxOpsConfig + VoxOpsChunkConfig,
>(
    container: &C,
    store: &VoxInterner<T>,
    lod: Lod,
    mesh_data: &mut MeshData,
) {
    let dims = container.chunk_dimensions();
    let stride = (64 / container.voxels_per_axis(lod)) as usize;
    let origins = (0..dims.y).step_by(stride).flat_map(|y| {
        (0..dims.z).step_by(stride).flat_map(move |z| {
            (0..dims.x)
                .step_by(stride)
                .map(move |x| UVec3::new(x, y, z).as_i64vec3())
        })
    });
    mesh_tiles(
        container,
        store,
        lod,
        mesh_data,
        origins,
        I64Vec3::ZERO..dims.as_i64vec3(),
        |p| container.local_chunk(UVec3::try_from(p).ok()?),
    );
}

/// Display meshing over the signed chunk map stored in a VTM model.
#[cfg(feature = "vtm")]
impl<T: VoxelTrait> crate::world::VoxModel<T> {
    /// Append the display surface of all occupied chunks, including signed sites outside
    /// the local frame. Adjacent tiles share occupancy across their faces. Positions are
    /// binary32 world coordinates and can lose detail at large translations.
    ///
    /// Holds a read lock on the model's node store and orders occupied tiles by y, z, x.
    /// Release write guards on the store before calling. Temporary tile-index storage
    /// scales with the number of occupied tiles.
    pub fn generate_greedy_mesh_arrays(&self, lod: Lod, output: &mut MeshData) {
        use std::collections::BTreeSet;
        let stride = IVec3::splat((64 / self.voxels_per_axis(lod)) as i32);
        let mut tiles = BTreeSet::new();
        for (pos, chunk) in &self.chunks {
            if !chunk.is_empty() {
                let origin = pos.div_euclid(stride) * stride;
                tiles.insert((origin.y, origin.z, origin.x));
            }
        }
        let origins = tiles
            .into_iter()
            .map(|(y, z, x)| IVec3::new(x, y, z).as_i64vec3());
        let bounds = I64Vec3::splat(i64::from(i32::MIN))..I64Vec3::splat(i64::from(i32::MAX) + 1);
        mesh_tiles(
            self,
            &self.interner.read(),
            lod,
            output,
            origins,
            bounds,
            |p| self.chunks.get(&IVec3::try_from(p).ok()?),
        );
    }
}

/// Append each aligned 64-cell tile with occupancy from its six immediate neighbors.
/// Chunk positions and exclusive bounds are widened before computing halo addresses.
fn mesh_tiles<'a, T: VoxelTrait + 'a>(
    container: &(impl VoxOpsConfig + VoxOpsChunkConfig),
    store: &VoxInterner<T>,
    lod: Lod,
    mesh_data: &mut MeshData,
    origins: impl Iterator<Item = I64Vec3>,
    bounds: std::ops::Range<I64Vec3>,
    chunk_at: impl Fn(I64Vec3) -> Option<&'a VoxChunk<T>>,
) {
    let chunk_size = container.chunk_size();
    let voxels_per_axis = container.voxels_per_axis(lod);
    let max_depth = container.max_depth(lod);
    let voxel_size = container.voxel_size(lod);
    let mesh_max_depth = MaxDepth::new(6);
    let stride = i64::from(64 / voxels_per_axis);

    for origin in origins {
        let [x, y, z] = origin.to_array();
        let offset = origin.as_vec3() * chunk_size;
        let mut builder = OccupancyDataBuilder::default();

        #[cfg(feature = "trace_greedy_timings")]
        let mut timings = GreedyTimings::default();

        let mut got_something = false;

        let temp_y = y - 1;
        if temp_y >= bounds.start.y {
            for i in 0..stride {
                for j in 0..stride {
                    let position = I64Vec3::new(x + j, temp_y, z + i);
                    let chunk = if let Some(chunk) = chunk_at(position) {
                        chunk
                    } else {
                        continue;
                    };

                    if chunk.is_empty() {
                        continue;
                    }

                    generate_external_occupancy_mask(
                        store,
                        &mut builder,
                        &chunk.get_root_id(),
                        max_depth,
                        ExternalPlane::XZNeg,
                        UVec2::new(j as u32 * voxels_per_axis, i as u32 * voxels_per_axis),
                    );
                }
            }
        }

        let temp_y = y + stride;
        if temp_y < bounds.end.y {
            for i in 0..stride {
                for j in 0..stride {
                    let position = I64Vec3::new(x + j, temp_y, z + i);
                    let chunk = if let Some(chunk) = chunk_at(position) {
                        chunk
                    } else {
                        continue;
                    };

                    if chunk.is_empty() {
                        continue;
                    }

                    generate_external_occupancy_mask(
                        store,
                        &mut builder,
                        &chunk.get_root_id(),
                        max_depth,
                        ExternalPlane::XZPos,
                        UVec2::new(j as u32 * voxels_per_axis, i as u32 * voxels_per_axis),
                    );
                }
            }
        }

        let temp_x = x - 1;
        if temp_x >= bounds.start.x {
            for i in 0..stride {
                for j in 0..stride {
                    let position = I64Vec3::new(temp_x, y + j, z + i);
                    let chunk = if let Some(chunk) = chunk_at(position) {
                        chunk
                    } else {
                        continue;
                    };

                    if chunk.is_empty() {
                        continue;
                    }

                    generate_external_occupancy_mask(
                        store,
                        &mut builder,
                        &chunk.get_root_id(),
                        max_depth,
                        ExternalPlane::YZNeg,
                        UVec2::new(i as u32 * voxels_per_axis, j as u32 * voxels_per_axis),
                    );
                }
            }
        }

        let temp_x = x + stride;
        if temp_x < bounds.end.x {
            for i in 0..stride {
                for j in 0..stride {
                    let position = I64Vec3::new(temp_x, y + j, z + i);
                    let chunk = if let Some(chunk) = chunk_at(position) {
                        chunk
                    } else {
                        continue;
                    };

                    if chunk.is_empty() {
                        continue;
                    }

                    generate_external_occupancy_mask(
                        store,
                        &mut builder,
                        &chunk.get_root_id(),
                        max_depth,
                        ExternalPlane::YZPos,
                        UVec2::new(i as u32 * voxels_per_axis, j as u32 * voxels_per_axis),
                    );
                }
            }
        }

        let temp_z = z - 1;
        if temp_z >= bounds.start.z {
            for i in 0..stride {
                for j in 0..stride {
                    let position = I64Vec3::new(x + j, y + i, temp_z);
                    let chunk = if let Some(chunk) = chunk_at(position) {
                        chunk
                    } else {
                        continue;
                    };

                    if chunk.is_empty() {
                        continue;
                    }

                    generate_external_occupancy_mask(
                        store,
                        &mut builder,
                        &chunk.get_root_id(),
                        max_depth,
                        ExternalPlane::XYNeg,
                        UVec2::new(j as u32 * voxels_per_axis, i as u32 * voxels_per_axis),
                    );
                }
            }
        }

        let temp_z = z + stride;
        if temp_z < bounds.end.z {
            for i in 0..stride {
                for j in 0..stride {
                    let position = I64Vec3::new(x + j, y + i, temp_z);
                    let chunk = if let Some(chunk) = chunk_at(position) {
                        chunk
                    } else {
                        continue;
                    };

                    if chunk.is_empty() {
                        continue;
                    }

                    generate_external_occupancy_mask(
                        store,
                        &mut builder,
                        &chunk.get_root_id(),
                        max_depth,
                        ExternalPlane::XYPos,
                        UVec2::new(j as u32 * voxels_per_axis, i as u32 * voxels_per_axis),
                    );
                }
            }
        }

        for k in 0..stride {
            for i in 0..stride {
                for j in 0..stride {
                    let position = I64Vec3::new(x + j, y + k, z + i);
                    let chunk = if let Some(chunk) = chunk_at(position) {
                        chunk
                    } else {
                        continue;
                    };

                    if chunk.is_empty() {
                        continue;
                    }

                    got_something = true;

                    generate_occupancy_masks(
                        store,
                        &mut builder,
                        &chunk.get_root_id(),
                        max_depth,
                        UVec3::new(
                            j as u32 * voxels_per_axis,
                            k as u32 * voxels_per_axis,
                            i as u32 * voxels_per_axis,
                        ),
                        #[cfg(feature = "trace_greedy_timings")]
                        &mut timings,
                    );
                }
            }
        }

        if !got_something {
            continue;
        }

        let occupancy_data = builder.build();

        generate_greedy_mesh_arrays(
            &occupancy_data,
            mesh_data,
            mesh_max_depth,
            offset,
            voxel_size,
            #[cfg(feature = "trace_greedy_timings")]
            &mut timings,
        );
    }
}

/// Appends a greedy mesh for one chunk at the selected LOD.
///
/// A `true` entry in `clear_external_planes` treats the corresponding outside
/// plane as occupied, suppressing faces on that chunk boundary. Plane order is
/// positive YZ, negative YZ, positive XZ, negative XZ, positive XY, negative XY.
pub fn chunk_generate_greedy_mesh_arrays_ext<T: VoxelTrait>(
    chunk: &VoxChunk<T>,
    interner: &VoxInterner<T>,
    mesh_data: &mut MeshData,
    offset: Vec3,
    lod: Lod,
    clear_external_planes: [bool; 6],
    #[cfg(feature = "trace_greedy_timings")] timings: &mut GreedyTimings,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("chunk_generate_greedy_mesh_arrays_ext");

    let voxel_size = chunk.voxel_size(lod);

    #[cfg(feature = "trace_greedy_timings")]
    let timing_builder_default = Instant::now();

    let mut builder = OccupancyDataBuilder::default();

    #[cfg(feature = "trace_greedy_timings")]
    {
        timings.builder_default = timing_builder_default.elapsed();
    }

    /// External neighbor flags in the order accepted by the public chunk adapter.
    const EXTERNAL_PLANES: [ExternalPlane; 6] = [
        ExternalPlane::YZPos,
        ExternalPlane::YZNeg,
        ExternalPlane::XZPos,
        ExternalPlane::XZNeg,
        ExternalPlane::XYPos,
        ExternalPlane::XYNeg,
    ];

    #[cfg(feature = "trace_greedy_timings")]
    let timing_filling_external = Instant::now();

    for external_plane in EXTERNAL_PLANES {
        if clear_external_planes[external_plane as usize] {
            builder.fill_external_side(external_plane);
        }
    }

    #[cfg(feature = "trace_greedy_timings")]
    {
        timings.filling_external = timing_filling_external.elapsed();
    }

    let max_depth = chunk.max_depth(lod);

    generate_occupancy_masks(
        interner,
        &mut builder,
        &chunk.get_root_id(),
        max_depth,
        UVec3::ZERO,
        #[cfg(feature = "trace_greedy_timings")]
        timings,
    );

    #[cfg(feature = "trace_greedy_timings")]
    let timing_build_occupancy_masks = Instant::now();

    let occupancy_data = builder.build();

    #[cfg(feature = "trace_greedy_timings")]
    {
        timings.build_occupancy_masks = timing_build_occupancy_masks.elapsed();
    }

    generate_greedy_mesh_arrays(
        &occupancy_data,
        mesh_data,
        max_depth,
        offset,
        voxel_size,
        #[cfg(feature = "trace_greedy_timings")]
        timings,
    );
}

/// Boundary checks for indexed geometry independent of host allocation size.
#[cfg(test)]
mod tests {
    use super::quad_indices;

    /// The final four slots are usable and crossing the boundary always fails.
    #[test]
    fn final_addressable_quad() {
        let last = u32::MAX;
        assert_eq!(
            quad_indices(last as usize - 3),
            [last - 1, last - 2, last - 3, last, last - 3, last - 2]
        );
        assert!(std::panic::catch_unwind(|| quad_indices(last as usize - 2)).is_err());
        assert!(std::panic::catch_unwind(|| quad_indices(usize::MAX)).is_err());
    }
}
