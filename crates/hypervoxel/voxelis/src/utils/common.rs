//! Integer voxel addresses, dense material extraction and tree diagnostics.

use glam::IVec3;

use crate::{BlockId, MaxDepth, TraversalDepth, VoxInterner, VoxelTrait};

/// Encode the ten low bits of integer x, y and z fields as a Morton path.
/// Borrows the position expression once and supports const evaluation.
#[macro_export]
macro_rules! encode_child_index_path_macro {
    ($position:expr) => {{
        /// Move bit n of the low ten input bits to output bit 3n.
        const fn spread(value: u32) -> u32 {
            let bits = value & 0x3ff;
            let bits = (bits | (bits << 16)) & 0x30000ff;
            let bits = (bits | (bits << 8)) & 0x300f00f;
            let bits = (bits | (bits << 4)) & 0x30c30c3;
            (bits | (bits << 2)) & 0x9249249
        }
        let position = &($position);
        spread(position.x as u32)
            | (spread(position.y as u32) << 1)
            | (spread(position.z as u32) << 2)
    }};
}

/// Select the x/y/z child using a depth with `current()` and `max()` accessors.
/// Evaluates each argument once. A terminal depth panics.
#[macro_export]
macro_rules! child_index_macro {
    ($position:expr, $depth:expr) => {{
        let depth = &($depth);
        $crate::child_index_macro_2!($position, depth.current(), depth.max())
    }};
}

/// Extract one x/y/z octant from integer fields and explicit integer levels.
/// Evaluates each argument once. Panics if the level has no next child
/// or its selected bit lies outside a native word.
#[macro_export]
macro_rules! child_index_macro_2 {
    (@shift $current:expr, $max:expr) => {{
        let max = $max;
        let current = $current;
        assert!(current < max, "terminal or reversed child depth");
        // Unsigned modular subtraction also gives the positive difference
        // across zero for signed levels, without signed overflow.
        let distance = (max as u128).wrapping_sub(current as u128);
        assert!(distance <= usize::BITS as u128, "child bit exceeds word width");
        (distance - 1) as usize
    }};
    ($position:expr, $current_depth:expr, $max_depth:expr) => {{
        let shift = $crate::child_index_macro_2!(@shift $current_depth, $max_depth);
        let position = &($position);
        ((position.x as usize >> shift) & 1)
            | (((position.y as usize >> shift) & 1) << 1)
            | (((position.z as usize >> shift) & 1) << 2)
    }};
}

/// Extract one quadtree child with x in bit zero and y in bit one.
/// Uses the same integer levels and panic conditions as [`child_index_macro_2!`].
/// Evaluates each argument once.
#[macro_export]
macro_rules! child_index_macro_2d {
    ($position:expr, $current_depth:expr, $max_depth:expr) => {{
        let shift = $crate::child_index_macro_2!(@shift $current_depth, $max_depth);
        let position = &($position);
        ((position.x as usize >> shift) & 1) | (((position.y as usize >> shift) & 1) << 1)
    }};
}

/// Select the child along a root-relative path, with x, y and z in bits 0, 1 and 2.
/// Coordinate bits above the requested level are ignored.
///
/// # Panics
/// A terminal depth has no child.
#[inline(always)]
pub const fn child_index(position: &IVec3, depth: &TraversalDepth) -> usize {
    child_index_macro!(position, depth)
}

/// Read bit `max - current - 1` of each coordinate after casting to `usize`.
/// Pack x first, then y and z in order of increasing bit significance.
///
/// # Panics
/// Requires `current < max` and a selected bit below `usize::BITS`.
#[inline(always)]
pub const fn child_index2(position: &IVec3, current: usize, max: usize) -> usize {
    child_index_macro_2!(position, current, max)
}

/// Interleave the ten low bits of each coordinate into a 30-bit Morton address.
/// Each three-bit group contains x in its least significant bit, then y and z.
/// Coordinates equal modulo 1024 encode the same path.
#[inline(always)]
pub const fn encode_child_index_path(position: &IVec3) -> u32 {
    encode_child_index_path_macro!(position)
}

/// Read a path suffix below a live node owned by this interner. Descent uses
/// the low `max - current` coordinate bits. Callers that require in-frame
/// positions validate them at their boundary. An empty child yields `None`.
/// A uniform leaf supplies the entire remaining cube. At the depth limit a
/// branch supplies its cached material, with the default treated as empty.
#[inline(always)]
pub fn get_at_depth<T: VoxelTrait>(
    interner: &VoxInterner<T>,
    mut node_id: BlockId,
    position: &IVec3,
    depth: &TraversalDepth,
) -> Option<T> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("get_at_depth");

    let max_depth = depth.max();
    let mut depth = depth.current();

    let default_t = T::default();

    while !node_id.is_empty() {
        if depth >= max_depth {
            let v = interner.get_value(&node_id);
            if v != &default_t {
                return Some(*v);
            } else {
                return None;
            }
        }

        if node_id.is_branch() {
            let index = child_index_macro_2!(position, depth, max_depth);
            node_id = interner.get_child_id(&node_id, index);
            depth += 1;
        } else {
            return Some(*interner.get_value(&node_id));
        }
    }

    None
}

/// Expand a live root from this interner into a cube of side `2^max_depth`.
/// The index of (x, y, z) is `x + side * (z + side * y)`. Uniform leaves
/// fill subcubes and branches at the requested resolution use their cached
/// material. The returned vector always owns one value per output cell.
pub fn to_vec<T: VoxelTrait>(
    interner: &VoxInterner<T>,
    root_id: &BlockId,
    max_depth: MaxDepth,
) -> Vec<T> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("to_vec");

    let max_depth = max_depth.max() as u32;
    let voxels_per_axis = 1 << max_depth;
    let size = voxels_per_axis * voxels_per_axis * voxels_per_axis;

    if !root_id.is_branch() {
        return vec![*interner.get_value(root_id); size];
    }

    let default_t = T::default();

    let mut data = vec![default_t; size];

    if root_id.is_empty() {
        return data;
    }

    let mut stack: Vec<(BlockId, IVec3, u32)> = Vec::with_capacity(64);
    stack.push((*root_id, IVec3::ZERO, 0));

    while let Some((node_id, pos, depth)) = stack.pop() {
        if node_id.is_branch() && (depth < max_depth) {
            let child_cube_half_side = 1 << (max_depth - depth - 1);
            let childs = interner.get_children_ref(&node_id);
            for i in (0..8).rev() {
                // SAFETY: `Children` is an eight-element array and this loop
                // restricts `i` to `0..8`.
                let child_id = unsafe { *childs.get_unchecked(i) };

                if !child_id.is_empty() {
                    let offset = IVec3::new(
                        (i & 1) as i32 * child_cube_half_side,
                        ((i & 2) >> 1) as i32 * child_cube_half_side,
                        ((i & 4) >> 2) as i32 * child_cube_half_side,
                    );

                    stack.push((child_id, pos + offset, depth + 1));
                }
            }
        } else {
            let value = *interner.get_value(&node_id);
            if value != default_t {
                let cube_side = (1 << (max_depth - depth)) as usize;
                fill_sub_volume(&mut data, pos, cube_side, voxels_per_axis, value);
            }
        }
    }

    data
}

/// Fill a traversal-aligned cube one contiguous x row at a time. The caller
/// supplies an in-bounds origin and side within the dense cubic allocation.
#[inline(always)]
fn fill_sub_volume<T: VoxelTrait>(
    data: &mut [T],
    pos: IVec3,
    cube_side: usize,
    voxels_per_axis: usize,
    value: T,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("fill_sub_volume");

    let pos_x = pos.x as usize;
    let pos_y = pos.y as usize;
    let pos_z = pos.z as usize;

    let stride_y = voxels_per_axis * voxels_per_axis;
    let stride_z = voxels_per_axis;

    for y in pos_y..(pos_y + cube_side) {
        let base_y = y * stride_y;
        for z in pos_z..(pos_z + cube_side) {
            let base_z = base_y + z * stride_z;

            let start_index = base_z + pos_x;
            let end_index = start_index + cube_side;

            // SAFETY: traversal-derived positions and `cube_side` stay within
            // the `voxels_per_axis³` buffer allocated by `to_vec`.
            unsafe {
                let slice = data.get_unchecked_mut(start_index..end_index);
                slice.fill(value);
            }
        }
    }
}

/// Print the live subtree with indentation. The supplied maximum depth is
/// a display label and does not truncate traversal.
pub fn dump_structure<T: VoxelTrait>(
    interner: &VoxInterner<T>,
    root_id: BlockId,
    max_depth: usize,
) {
    println!("\n=== Octree Structure Dump ===");
    println!("Max depth: {max_depth}");

    if !root_id.is_empty() {
        interner.dump_node(root_id, 0, "  ");
    } else {
        println!("Empty octree (no root)");
    }
    println!("=== End of Structure Dump ===\n");
}

/// Print the entire subtree reachable from the root with an empty indent prefix.
pub fn dump_root<T: VoxelTrait>(interner: &VoxInterner<T>, root_id: BlockId) {
    println!("\n=== Octree Root Dump ===");
    if !root_id.is_empty() {
        interner.dump_node(root_id, 0, "");
    } else {
        println!("Empty octree (no root)");
    }
    println!("=== End of Root Dump ===\n");
}

/// Diagnostic counts of occupied node occurrences across spatial paths in a DAG.
#[derive(Default)]
struct OctreeStats {
    /// Number of visits, counting shared handles separately at each occurrence.
    total_nodes: usize,
    /// Visits to internal subdivision nodes.
    branch_nodes: usize,
    /// Visits to occupied uniform leaves.
    leaf_nodes: usize,
    /// Deepest occupied level visited, with the root at zero.
    max_depth_reached: u8,
    /// Nonempty occurrences indexed by distance from the root.
    nodes_by_depth: Vec<usize>,
}

/// Print occupancy counts for a live tree, or an empty-root message. Cost
/// scales with spatial occurrences, including repeated visits to shared handles.
pub fn dump_statistics<T: VoxelTrait>(interner: &VoxInterner<T>, root_id: BlockId) {
    println!("\n=== Octree Statistics ===");
    if !root_id.is_empty() {
        let mut stats = OctreeStats::default();
        collect_stats(interner, root_id, 0, &mut stats);
        println!("Total nodes: {}", stats.total_nodes);
        println!("Branch nodes: {}", stats.branch_nodes);
        println!("Leaf nodes: {}", stats.leaf_nodes);
        println!("Max depth reached: {}", stats.max_depth_reached);
        println!("Nodes by depth:");
        for (depth, count) in stats.nodes_by_depth.iter().enumerate() {
            println!("  Depth {depth}: {count} nodes");
        }
    } else {
        println!("Empty octree (no statistics available)");
    }
    println!("=== End of Statistics ===\n");
}

/// Accumulate one nonempty subtree recursively, skipping absent child slots.
fn collect_stats<T: VoxelTrait>(
    interner: &VoxInterner<T>,
    node_id: BlockId,
    depth: u8,
    stats: &mut OctreeStats,
) {
    stats.total_nodes += 1;

    while stats.nodes_by_depth.len() <= depth as usize {
        stats.nodes_by_depth.push(0);
    }
    stats.nodes_by_depth[depth as usize] += 1;

    stats.max_depth_reached = stats.max_depth_reached.max(depth);

    match node_id.is_leaf() {
        true => {
            stats.leaf_nodes += 1;
        }
        false => {
            stats.branch_nodes += 1;
            let children = interner.get_children(&node_id);
            for child in children.iter() {
                if !child.is_empty() {
                    collect_stats(interner, *child, depth + 1, stats);
                }
            }
        }
    }
}
