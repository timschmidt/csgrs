//! Integer-material fixtures for one local tree. Constructors start with an
//! empty batch at full resolution. In-place generators overwrite selected
//! cells and preserve edits elsewhere. Terrain and noise use sampled f32 values.

use glam::{IVec3, Vec3};

use crate::{Batch, Lod, spatial::VoxOpsConfig};

/// Prepare the selected cube corners, optionally assigning distinct material IDs.
pub fn generate_corners<T: VoxOpsConfig>(
    tree: &T,
    corners: [bool; 8],
    unique_mats: bool,
) -> Batch<i32> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_corners");

    let mut batch = Batch::<i32>::new(tree.max_depth(Lod::new(0)));

    generate_corners_batch(&mut batch, corners, unique_mats);

    batch
}

/// Generates a batch of corner voxels for a voxel tree.
/// Corners are specified as a boolean array, where each element corresponds to a corner voxel.
/// The order of corners is:
/// * 0: bottom-left-back
/// * 1: bottom-right-back
/// * 2: bottom-left-front
/// * 3: bottom-right-front
/// * 4: top-left-back
/// * 5: top-right-back
/// * 6: top-left-front
/// * 7: top-right-front
pub fn generate_corners_batch(batch: &mut Batch<i32>, corners: [bool; 8], unique_mats: bool) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_corners_batch");

    let voxels_per_axis = batch.voxels_per_axis(Lod::new(0)) as i32;

    let max = voxels_per_axis - 1;

    // bottom-left-back corner
    if corners[0] {
        batch.just_set(IVec3::new(0, 0, 0), 1);
    }

    // bottom-right-back corner
    if corners[1] {
        batch.just_set(IVec3::new(max, 0, 0), if unique_mats { 2 } else { 1 });
    }

    // bottom-left-front corner
    if corners[2] {
        batch.just_set(IVec3::new(0, 0, max), if unique_mats { 3 } else { 1 });
    }

    // bottom-right-front corner
    if corners[3] {
        batch.just_set(IVec3::new(max, 0, max), if unique_mats { 4 } else { 1 });
    }

    // top-left-back corner
    if corners[4] {
        batch.just_set(IVec3::new(0, max, 0), if unique_mats { 5 } else { 1 });
    }

    // top-right-back corner
    if corners[5] {
        batch.just_set(IVec3::new(max, max, 0), if unique_mats { 6 } else { 1 });
    }

    // top-left-front corner
    if corners[6] {
        batch.just_set(IVec3::new(0, max, max), if unique_mats { 7 } else { 1 });
    }

    // top-right-front corner
    if corners[7] {
        batch.just_set(IVec3::new(max, max, max), if unique_mats { 8 } else { 1 });
    }
}

/// Prepare the in-frame lattice points within a closed Euclidean ball of nonnegative integer radius.
pub fn generate_sphere<T: VoxOpsConfig>(
    tree: &T,
    center: IVec3,
    radius: i32,
    value: i32,
) -> Batch<i32> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_sphere");

    let mut batch = Batch::<i32>::new(tree.max_depth(Lod::new(0)));

    generate_sphere_batch(&mut batch, center, radius, value);

    batch
}

/// Write the supplied value at lattice points whose squared distance is at most the squared radius. A negative radius panics before editing.
pub fn generate_sphere_batch(batch: &mut Batch<i32>, center: IVec3, radius: i32, value: i32) {
    assert!(radius >= 0, "negative sphere radius");

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_sphere_batch");

    let (cx, cy, cz) = (center.x, center.y, center.z);
    let radius_squared = i128::from(radius).pow(2);

    let voxels_per_axis = batch.voxels_per_axis(Lod::new(0)) as i32;

    let mut position = IVec3::ZERO;

    for y in 0..voxels_per_axis {
        position.y = y;
        for z in 0..voxels_per_axis {
            position.z = z;
            for x in 0..voxels_per_axis {
                let dx = i128::from(x) - i128::from(cx);
                let dy = i128::from(y) - i128::from(cy);
                let dz = i128::from(z) - i128::from(cz);

                let distance_squared = dx * dx + dy * dy + dz * dz;

                if distance_squared <= radius_squared {
                    position.x = x;
                    batch.just_set(position, value);
                }
            }
        }
    }
}

/// Prepare material one on the even parity class of the local grid.
pub fn generate_checkerboard<T: VoxOpsConfig>(tree: &T) -> Batch<i32> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_checkerboard");

    let lod = Lod::new(0);

    let mut batch = Batch::<i32>::new(tree.max_depth(lod));

    generate_checkerboard_batch(&mut batch);

    batch
}

/// Write material one where the sum of the three coordinates is even.
pub fn generate_checkerboard_batch(batch: &mut Batch<i32>) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_checkerboard_batch");

    let lod = Lod::new(0);
    let voxels_per_axis = batch.voxels_per_axis(lod) as i32;

    for y in 0..voxels_per_axis {
        for z in 0..voxels_per_axis {
            for x in 0..voxels_per_axis {
                if (x + y + z) % 2 == 0 {
                    batch.just_set(IVec3::new(x, y, z), 1);
                }
            }
        }
    }
}

/// Prepare a Cartesian lattice with four-cell spacing starting at the origin.
pub fn generate_sparse_fill<T: VoxOpsConfig>(tree: &T) -> Batch<i32> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_sparse_fill");

    let lod = Lod::new(0);

    let mut batch = Batch::<i32>::new(tree.max_depth(lod));

    generate_sparse_fill_batch(&mut batch);

    batch
}

/// Write material one at coordinates divisible by four on all axes.
pub fn generate_sparse_fill_batch(batch: &mut Batch<i32>) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_sparse_fill_batch");

    let lod = Lod::new(0);
    let voxels_per_axis = batch.voxels_per_axis(lod) as i32;

    for y in (0..voxels_per_axis).step_by(4) {
        for z in (0..voxels_per_axis).step_by(4) {
            for x in (0..voxels_per_axis).step_by(4) {
                batch.just_set(IVec3::new(x, y, z), 1);
            }
        }
    }
}

/// Prepare a one-cell shell on the six faces of the tree cube.
pub fn generate_hollow_cube<T: VoxOpsConfig>(tree: &T) -> Batch<i32> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_hollow_cube");

    let lod = Lod::new(0);

    let mut batch = Batch::<i32>::new(tree.max_depth(lod));

    generate_hollow_cube_batch(&mut batch);

    batch
}

/// Write material one wherever at least one coordinate is zero or the final index.
pub fn generate_hollow_cube_batch(batch: &mut Batch<i32>) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_hollow_cube_batch");

    let lod = Lod::new(0);
    let voxels_per_axis = batch.voxels_per_axis(lod) as i32;

    for y in 0..voxels_per_axis {
        for z in 0..voxels_per_axis {
            for x in 0..voxels_per_axis {
                let is_edge = x == 0
                    || x == voxels_per_axis - 1
                    || y == 0
                    || y == voxels_per_axis - 1
                    || z == 0
                    || z == voxels_per_axis - 1;
                if is_edge {
                    batch.just_set(IVec3::new(x, y, z), 1);
                }
            }
        }
    }
}

/// Prepare the main lattice diagonal with material one.
pub fn generate_diagonal<T: VoxOpsConfig>(tree: &T) -> Batch<i32> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_diagonal");

    let lod = Lod::new(0);

    let mut batch = Batch::<i32>::new(tree.max_depth(lod));

    generate_diagonal_batch(&mut batch);

    batch
}

/// Write material one where all three local coordinates coincide.
pub fn generate_diagonal_batch(batch: &mut Batch<i32>) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_diagonal_batch");

    let lod = Lod::new(0);
    let voxels_per_axis = batch.voxels_per_axis(lod) as i32;

    for y in 0..voxels_per_axis {
        for z in 0..voxels_per_axis {
            for x in 0..voxels_per_axis {
                if x == y && x == z {
                    batch.just_set(IVec3::new(x, y, z), 1);
                }
            }
        }
    }
}

/// Prepare columns or top sites from sampled horizontal OpenSimplex2 noise.
pub fn generate_terrain<T: VoxOpsConfig>(
    tree: &T,
    voxel_size: f32,
    scale: f32,
    offset: Vec3,
    surface_only: bool,
) -> Batch<i32> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_terrain");

    let mut batch = Batch::<i32>::new(tree.max_depth(Lod::new(0)));

    generate_terrain_batch(&mut batch, voxel_size, scale, offset, surface_only);

    batch
}

/// Sample the scaled, offset x/z plane and remap noise to a height modulo the grid side. Write material one at the top or from zero through the top.
pub fn generate_terrain_batch(
    batch: &mut Batch<i32>,
    voxel_size: f32,
    scale: f32,
    offset: Vec3,
    surface_only: bool,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_terrain_batch");

    let lod = Lod::new(0);
    let voxels_per_axis = batch.voxels_per_axis(lod) as i32;

    let mut noise = fastnoise_lite::FastNoiseLite::new();
    noise.set_noise_type(Some(fastnoise_lite::NoiseType::OpenSimplex2));

    for z in 0..voxels_per_axis {
        for x in 0..voxels_per_axis {
            let noise_value = noise.get_noise_2d(
                (offset.x + (x as f32 * voxel_size)) * scale,
                (offset.z + (z as f32 * voxel_size)) * scale,
            );
            let noise_value = (noise_value + 1.0) / 2.0;
            let y = noise_value * voxels_per_axis as f32;
            let y = y as u32;

            let local_y = (y % voxels_per_axis as u32) as i32;

            if surface_only {
                assert!(local_y < voxels_per_axis);
                batch.just_set(IVec3::new(x, local_y, z), 1);
            } else {
                for local_y in 0..=local_y {
                    assert!(local_y < voxels_per_axis);
                    batch.just_set(IVec3::new(x, local_y, z), 1);
                }
            }
        }
    }
}

/// Use the same wrapped noise height as the single-material terrain. Filled columns have up to three top sites of material one, two of material two and material three below.
pub fn generate_terrain_batch_3_mats(
    batch: &mut Batch<i32>,
    voxel_size: f32,
    scale: f32,
    offset: Vec3,
    surface_only: bool,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_terrain_batch_3_mats");

    let lod = Lod::new(0);
    let voxels_per_axis = batch.voxels_per_axis(lod) as i32;

    let mut noise = fastnoise_lite::FastNoiseLite::new();
    noise.set_noise_type(Some(fastnoise_lite::NoiseType::OpenSimplex2));

    for z in 0..voxels_per_axis {
        for x in 0..voxels_per_axis {
            let noise_value = noise.get_noise_2d(
                (offset.x + (x as f32 * voxel_size)) * scale,
                (offset.z + (z as f32 * voxel_size)) * scale,
            );
            let noise_value = (noise_value + 1.0) / 2.0;
            let y = noise_value * voxels_per_axis as f32;
            let y = y as u32;

            let local_y = (y % voxels_per_axis as u32) as i32;

            if surface_only {
                assert!(local_y < voxels_per_axis);
                batch.just_set(IVec3::new(x, local_y, z), 1);
            } else {
                for y in 0..=local_y {
                    assert!(y < voxels_per_axis);
                    let value = if y >= local_y - 2 {
                        1
                    } else if y >= local_y - 4 {
                        2
                    } else {
                        3
                    };
                    batch.just_set(IVec3::new(x, y, z), value);
                }
            }
        }
    }
}

/// Prepare material one at sites meeting the normalized OpenSimplex2 threshold.
pub fn generate_perlin_3d<T: VoxOpsConfig>(
    tree: &T,
    voxel_size: f32,
    scale: f32,
    offset: Vec3,
    threshold: f32,
) -> Batch<i32> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_perlin_3d");

    let lod = Lod::new(0);

    let mut batch = Batch::<i32>::new(tree.max_depth(lod));

    generate_perlin_3d_batch(&mut batch, voxel_size, scale, offset, threshold);

    batch
}

/// Sample OpenSimplex2 at scaled, offset 3D coordinates. Include sites whose noise, mapped by (n+1)/2, meets or exceeds the threshold.
pub fn generate_perlin_3d_batch(
    batch: &mut Batch<i32>,
    voxel_size: f32,
    scale: f32,
    offset: Vec3,
    threshold: f32,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_perlin_3d_batch");

    let lod = Lod::new(0);
    let voxels_per_axis = batch.voxels_per_axis(lod) as i32;

    let mut noise = fastnoise_lite::FastNoiseLite::new();
    noise.set_noise_type(Some(fastnoise_lite::NoiseType::OpenSimplex2));

    for y in 0..voxels_per_axis {
        for z in 0..voxels_per_axis {
            for x in 0..voxels_per_axis {
                let noise_value = noise.get_noise_3d(
                    (offset.x + (x as f32 * voxel_size)) * scale,
                    (offset.y + (y as f32 * voxel_size)) * scale,
                    (offset.z + (z as f32 * voxel_size)) * scale,
                );
                let noise_value = (noise_value + 1.0) / 2.0;
                if noise_value >= threshold {
                    batch.just_set(IVec3::new(x, y, z), 1);
                }
            }
        }
    }
}

/// Check lattice-ball inclusion at integer range limits and at a point radius.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        MaxDepth, VoxInterner,
        spatial::{VoxOpsBatch, VoxOpsRead, VoxTree},
    };

    /// A ball tangent to x=0 selects only the origin on that plane and the whole next plane.
    #[test]
    fn sphere_uses_wide_squared_distances() {
        let mut interner = VoxInterner::with_memory_budget(4096);
        let mut tree = VoxTree::new(MaxDepth::new(1));
        let batch = generate_sphere(&tree, IVec3::new(i32::MAX, 0, 0), i32::MAX, 1);
        assert!(tree.apply_batch(&mut interner, &batch));
        for x in 0..2 {
            for y in 0..2 {
                for z in 0..2 {
                    assert_eq!(
                        tree.get(&interner, IVec3::new(x, y, z)),
                        (x == 1 || y + z == 0).then_some(1)
                    );
                }
            }
        }
        let distant = generate_sphere(&tree, IVec3::splat(i32::MIN), i32::MAX, 1);
        assert!(!distant.has_patches());
    }

    /// A zero-radius lattice ball includes exactly its in-frame center.
    #[test]
    fn point_sphere_selects_one_lattice_site() {
        let mut interner = VoxInterner::with_memory_budget(4096);
        let mut tree = VoxTree::new(MaxDepth::new(1));
        let batch = generate_sphere(&tree, IVec3::Y, 0, 3);
        assert!(tree.apply_batch(&mut interner, &batch));
        for x in 0..2 {
            for y in 0..2 {
                for z in 0..2 {
                    let pos = IVec3::new(x, y, z);
                    assert_eq!(tree.get(&interner, pos), (pos == IVec3::Y).then_some(3));
                }
            }
        }
    }
}
