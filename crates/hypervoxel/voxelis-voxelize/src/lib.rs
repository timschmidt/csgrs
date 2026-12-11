//! Parallel, tolerance-based OBJ surface voxelization for Voxelis models.
//!
//! [`Voxelizer`] partitions triangle faces by chunk, samples candidate cells
//! with `voxelis-math`, and applies the resulting [`Batch`] values to a
//! [`VoxModel`]. The result is a rendering/storage approximation rather than a
//! proof of source-mesh topology.

use std::{
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    time::{Duration, Instant},
};

#[cfg(feature = "memory_stats")]
use std::{fmt::Write, sync::Mutex};

use crossbeam::channel::bounded;
use glam::{DVec3, IVec3};
#[cfg(feature = "memory_stats")]
use indicatif::ProgressState;
use indicatif::{ProgressBar, ProgressStyle};
use rayon::prelude::*;
use rustc_hash::FxHashMap;

use voxelis_math::sample_triangle_cube_overlap;

use voxelis::{
    Batch, Lod, MaxDepth,
    io::Obj,
    spatial::{VoxOpsBatch, VoxOpsConfig, VoxOpsState, VoxOpsWrite},
    world::VoxModel,
};

#[cfg(feature = "memory_stats")]
/// Layout for chunk progress under the active statistics configuration.
const PROGRESS_TEMPLATE: &str = "{spinner:.green} [{elapsed_precise}] [{wide_bar:.cyan/blue}] {human_pos}/{human_len} ({eta_precise:.0} {stats})";

#[cfg(not(feature = "memory_stats"))]
/// Layout for chunk progress under the active statistics configuration.
const PROGRESS_TEMPLATE: &str = "{spinner:.green} [{elapsed_precise}] [{wide_bar:.cyan/blue}] {human_pos}/{human_len} ({eta_precise:.0})";

/// Fraction of a finest cell used to pad the surface sampler's candidate bounds.
const CELL_PADDING: f64 = 1e-7;

/// Admit a finite, positive world-space chunk edge before any coordinate conversion.
fn chunk_edge(size: f32) -> f64 {
    assert!(
        size.is_finite() && size > 0.0,
        "expected a finite positive chunk edge"
    );
    f64::from(size)
}

/// Narrow integral chunk coordinates only when all three fit in the local grid.
fn chunk_index(index: DVec3) -> IVec3 {
    assert!(
        index.is_finite()
            && index.min_element() >= 0.0
            && index.max_element() <= f64::from(i32::MAX),
        "chunk coordinate outside nonnegative i32 grid"
    );
    index.as_ivec3()
}

/// Human-readable binary byte count used in progress output.
pub struct ByteSize(
    /// Byte count rendered with binary prefixes.
    pub usize,
);

impl std::fmt::Display for ByteSize {
    /// Print bytes below 1024, then KiB, MiB or GiB with three decimal places.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.0 < 1024 {
            write!(f, "{} B", self.0)
        } else if self.0 < 1024 * 1024 {
            write!(f, "{:.3} KiB", self.0 as f64 / 1024.0)
        } else if self.0 < 1024 * 1024 * 1024 {
            write!(f, "{:.3} MiB", self.0 as f64 / (1024.0 * 1024.0))
        } else {
            write!(f, "{:.3} GiB", self.0 as f64 / (1024.0 * 1024.0 * 1024.0))
        }
    }
}

/// OBJ-to-`VoxModel<i32>` surface voxelization workflow.
pub struct Voxelizer {
    /// Parsed source mesh.
    pub mesh: Obj,
    /// Destination model; occupied surface voxels use value `1`.
    pub model: VoxModel<i32>,
}

/// Input shared by the face tests for a single candidate chunk.
struct ChunkVoxelization<'a> {
    /// Signed chunk-grid position relative to the mesh minimum.
    position: IVec3,
    /// Tree depth of the output patch batch.
    depth: MaxDepth,
    /// World-space edge of one chunk.
    chunk_world_size: f64,
    /// World-space width of a finest-level cell.
    voxel_size: f64,
    /// Number of finest-level cells along each chunk edge.
    voxels_per_axis: usize,
    /// OBJ bounding-box minimum subtracted from each source vertex.
    mesh_min: DVec3,
    /// Scheduled triples of one-based indices into the source vertices.
    faces: &'a [IVec3],
    /// Source-space binary64 OBJ positions.
    vertices: &'a [DVec3],
}

impl Voxelizer {
    /// Create an empty sparse destination. The chunk edge must be finite and positive.
    pub fn empty(
        max_depth: MaxDepth,
        chunk_world_size: f32,
        mesh: Obj,
        memory_budget: usize,
    ) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Voxelizer::empty");

        chunk_edge(chunk_world_size);
        Self {
            mesh,
            model: VoxModel::empty(max_depth, chunk_world_size, memory_budget),
        }
    }

    /// Allocate a dense grid from the mesh extent in chunk units. The uppermost vertex
    /// belongs to the chunk beginning at that coordinate when it falls on a boundary.
    /// Invalid edge lengths or unrepresentable dimensions panic before allocation.
    pub fn new(
        max_depth: MaxDepth,
        chunk_world_size: f32,
        mesh: Obj,
        memory_budget: usize,
    ) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Voxelizer::new");

        let last = chunk_index((mesh.size / chunk_edge(chunk_world_size)).floor());
        assert!(
            last.max_element() < i32::MAX,
            "exclusive chunk dimension exceeds i32"
        );
        let world_bounds = last + IVec3::ONE;

        Self {
            mesh,
            model: VoxModel::with_dimensions(
                max_depth,
                chunk_world_size,
                world_bounds,
                memory_budget,
            ),
        }
    }

    /// Removes all destination chunks without changing the source mesh.
    pub fn clear(&mut self) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Voxelizer::clear");

        self.model.clear();
    }

    /// Schedule each face in the nonnegative chunks that can survive the padded overlap
    /// check. Use closed bounds at chunk interfaces, including the lower neighbor.
    fn face_to_chunk_map(&self) -> FxHashMap<IVec3, Vec<IVec3>> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Voxelizer::face_to_chunk_map");

        let mut chunk_face_map: FxHashMap<IVec3, Vec<IVec3>> = FxHashMap::default();

        let mesh_min = self.mesh.aabb.0;

        let voxels_per_axis = self.model.voxels_per_axis(Lod::new(0));
        let edge = chunk_edge(self.model.chunk_world_size);
        // The narrow phase pads both ends of the clipped overlap by CELL_PADDING.
        let pad = DVec3::splat(2.0 * CELL_PADDING / f64::from(voxels_per_axis));

        for face in &self.mesh.faces {
            let v1 = self.mesh.vertices[(face.x - 1) as usize] - mesh_min;
            let v2 = self.mesh.vertices[(face.y - 1) as usize] - mesh_min;
            let v3 = self.mesh.vertices[(face.z - 1) as usize] - mesh_min;

            let min = v1.min(v2).min(v3);
            let max = v1.max(v2).max(v3);

            let lower = ((min / edge - pad).ceil() - DVec3::ONE).max(DVec3::ZERO);
            let min_chunk = chunk_index(lower);
            let max_chunk = chunk_index((max / edge + pad).floor());

            for chunk_y in min_chunk.y..=max_chunk.y {
                for chunk_z in min_chunk.z..=max_chunk.z {
                    for chunk_x in min_chunk.x..=max_chunk.x {
                        let chunk_position = IVec3::new(chunk_x, chunk_y, chunk_z);

                        chunk_face_map
                            .entry(chunk_position)
                            .or_default()
                            .push(*face);
                    }
                }
            }
        }

        chunk_face_map
    }

    /// Sample scheduled triangle bounds within one chunk and return its occupied
    /// cell writes, or None if the tolerant sampler accepted no candidates.
    fn voxelize_chunk(input: ChunkVoxelization<'_>) -> Option<Batch<i32>> {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Voxelizer::voxelize_chunk");

        let ChunkVoxelization {
            position,
            depth,
            chunk_world_size,
            voxel_size,
            voxels_per_axis,
            mesh_min,
            faces,
            vertices,
        } = input;

        let epsilon = voxel_size * CELL_PADDING;
        let splat = DVec3::splat(epsilon);

        let mut batch = Batch::new(depth);

        let chunk_world_position = position.as_dvec3() * chunk_world_size;

        let chunk_world_min = chunk_world_position;
        let chunk_extent = DVec3::splat(chunk_world_size);

        for face in faces.iter() {
            let v1 = vertices[(face.x - 1) as usize] - mesh_min;
            let v2 = vertices[(face.y - 1) as usize] - mesh_min;
            let v3 = vertices[(face.z - 1) as usize] - mesh_min;

            let face_min = v1.min(v2).min(v3);
            let face_max = v1.max(v2).max(v3);

            let overlap_min = (face_min - chunk_world_min).max(DVec3::ZERO) - splat;
            let overlap_max = (face_max - chunk_world_min).min(chunk_extent) + splat;

            if overlap_min.x >= overlap_max.x
                || overlap_min.y >= overlap_max.y
                || overlap_min.z >= overlap_max.z
            {
                continue;
            }

            let local_min_voxel = (overlap_min / voxel_size).floor().as_ivec3();
            let local_max_voxel = (overlap_max / voxel_size).ceil().as_ivec3();

            let local_min_voxel =
                local_min_voxel.clamp(IVec3::ZERO, IVec3::splat(voxels_per_axis as i32 - 1));
            let local_max_voxel =
                local_max_voxel.clamp(IVec3::ZERO, IVec3::splat(voxels_per_axis as i32 - 1));

            for y in local_min_voxel.y..=local_max_voxel.y {
                for z in local_min_voxel.z..=local_max_voxel.z {
                    for x in local_min_voxel.x..=local_max_voxel.x {
                        let world_voxel_position =
                            chunk_world_min + DVec3::new(x as f64, y as f64, z as f64) * voxel_size;

                        // Expand both sides to retain near-boundary contacts.
                        let world_min_position = world_voxel_position - splat;
                        let world_max_position =
                            world_voxel_position + DVec3::splat(voxel_size) + splat;

                        if sample_triangle_cube_overlap(
                            (v1, v2, v3),
                            (world_min_position, world_max_position),
                        ) {
                            batch.just_set(IVec3::new(x, y, z), 1);
                        }
                    }
                }
            }
        }

        if batch.has_patches() {
            Some(batch)
        } else {
            None
        }
    }

    /// Send nonempty patch batches from parallel face workers through a bounded
    /// channel. Apply each batch under the destination store lock. The node budget
    /// excludes face maps, vertices, pending batches and worker storage.
    fn voxelize_face_schedule(&mut self, chunk_face_map: FxHashMap<IVec3, Vec<IVec3>>) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Voxelizer::voxelize_face_schedule");

        let (tx, rx) = bounded::<(IVec3, Batch<i32>)>(1024);

        let lod = Lod::new(0);

        let depth = self.model.max_depth(lod);
        let voxels_per_axis = self.model.voxels_per_axis(lod) as usize;
        let voxel_size = self.model.chunk_world_size as f64 / voxels_per_axis as f64;
        let chunk_world_size = self.model.chunk_world_size as f64;
        let mesh_min = self.mesh.aabb.0;
        let vertices = self.mesh.vertices.clone();

        let chunk_positions = chunk_face_map.keys().cloned().collect::<Vec<_>>();

        let chunks_to_process = chunk_positions.len();
        println!(" Chunks to process: {chunks_to_process}");

        let early_quit_no_faces = Arc::new(AtomicUsize::new(0));
        let early_quit_empty_faces = Arc::new(AtomicUsize::new(0));
        let early_quit_empty_batch = Arc::new(AtomicUsize::new(0));
        let processed_chunks = Arc::new(AtomicUsize::new(0));

        let early_quit_no_faces_clone = early_quit_no_faces.clone();
        let early_quit_empty_faces_clone = early_quit_empty_faces.clone();
        let early_quit_empty_batch_clone = early_quit_empty_batch.clone();
        let processed_chunks_clone = processed_chunks.clone();

        let stop_signal: Arc<AtomicBool> = Arc::new(AtomicBool::new(false));
        let stop_signal_clone = stop_signal.clone();

        let handle = std::thread::spawn(move || {
            println!("Voxelizing {} chunks in parallel", chunk_positions.len());

            chunk_positions.par_iter().for_each(|chunk_position| {
                if stop_signal_clone.load(Ordering::Relaxed) {
                    return;
                }

                let Some(faces) = chunk_face_map.get(chunk_position) else {
                    early_quit_no_faces_clone.fetch_add(1, Ordering::SeqCst);
                    return;
                };

                if faces.is_empty() {
                    early_quit_empty_faces_clone.fetch_add(1, Ordering::SeqCst);
                    return;
                }

                let Some(batch) = Self::voxelize_chunk(ChunkVoxelization {
                    position: *chunk_position,
                    depth,
                    chunk_world_size,
                    voxel_size,
                    voxels_per_axis,
                    mesh_min,
                    faces,
                    vertices: &vertices,
                }) else {
                    early_quit_empty_batch_clone.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                    return;
                };

                if batch.has_patches() {
                    processed_chunks_clone.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
                    tx.send((*chunk_position, batch))
                        .expect("Failed to send batch to main thread");
                }
            });

            drop(tx);
        });

        let interner_arc = self.model.get_interner();
        let mut interner = interner_arc.write();

        println!("Applying batches to chunks");

        let bar = ProgressBar::new(chunks_to_process as u64);

        #[cfg(feature = "memory_stats")]
        let total_memory = interner.stats().requested_budget;
        #[cfg(feature = "memory_stats")]
        let interner_stats = Arc::new(Mutex::new(interner.stats()));
        #[cfg(feature = "memory_stats")]
        let interner_stats_clone = interner_stats.clone();

        let style = ProgressStyle::with_template(PROGRESS_TEMPLATE).unwrap();

        #[cfg(feature = "memory_stats")]
        let style = style.with_key("stats", move |_state: &ProgressState, w: &mut dyn Write| {
            write!(w, "{}", {
                let stats = interner_stats_clone.lock().unwrap();
                let used_memory = stats.alive_nodes * stats.node_size;

                format!("{} / {}", ByteSize(used_memory), ByteSize(total_memory),)
            })
            .unwrap()
        });

        bar.set_style(style.progress_chars("#>-"));

        bar.enable_steady_tick(Duration::from_millis(16));

        for (chunk_position, batch) in rx.iter() {
            self.model
                .get_or_create_chunk(chunk_position)
                .apply_batch(&mut interner, &batch);

            #[cfg(feature = "memory_stats")]
            {
                let stats = interner.stats();
                interner_stats.lock().unwrap().clone_from(&stats);
            }

            bar.inc(1);
        }

        bar.finish();

        println!(
            "Early quits: no faces: {}, empty faces: {}, empty batch: {}",
            early_quit_no_faces.load(std::sync::atomic::Ordering::SeqCst),
            early_quit_empty_faces.load(std::sync::atomic::Ordering::SeqCst),
            early_quit_empty_batch.load(std::sync::atomic::Ordering::SeqCst)
        );
        println!(
            "Processed chunks: {}",
            processed_chunks.load(std::sync::atomic::Ordering::SeqCst)
        );

        handle.join().unwrap();
    }

    /// Mark referenced vertices relative to the mesh minimum. Chunk and cell boundaries
    /// belong to the higher half-open cell. Existing occupied cells survive. Stage one
    /// address per face corner before editing so invalid coordinates or face indices
    /// leave prior cells intact. This temporary storage is outside the node budget.
    pub fn simple_voxelize(&mut self) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Voxelizer::simple_voxelize");

        let voxels_per_axis = self.model.voxels_per_axis(Lod::new(0));
        let edge = chunk_edge(self.model.chunk_world_size);

        let now = Instant::now();

        let mesh_min = self.mesh.aabb.0;

        let mut cells = Vec::new();
        for face in &self.mesh.faces {
            for vertex_index in [face.x, face.y, face.z] {
                let vertex = self.mesh.vertices[(vertex_index - 1) as usize] - mesh_min;
                let position = vertex / edge;
                let chunk = chunk_index(position.floor());
                let local = ((position - chunk.as_dvec3()) * f64::from(voxels_per_axis))
                    .floor()
                    .as_ivec3();
                cells.push((chunk, local));
            }
        }

        let interner = self.model.get_interner();
        let mut interner = interner.write();
        for (chunk, local) in cells {
            self.model
                .get_or_create_chunk(chunk)
                .set(&mut interner, local, 1);
        }

        println!("Simple voxelize took: {:?}", now.elapsed());
    }

    /// Add the sampled surface of the source mesh to the destination. Closed cells on
    /// both sides of an interior chunk face can receive material one. The source AABB
    /// minimum defines the grid origin. Unreferenced vertices can affect this origin.
    ///
    /// Chunk scheduling is an internal phase of this operation, so callers do
    /// not need to construct, own, or pass an intermediate face map.
    pub fn voxelize(&mut self) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Voxelizer::voxelize");

        println!("Voxelize started");

        let face_to_chunk_map_time = Instant::now();

        println!("Building face-to-chunk mapping");

        let chunk_face_map = self.face_to_chunk_map();

        let face_to_chunk_map_time = face_to_chunk_map_time.elapsed();

        let voxelize_time = Instant::now();

        println!("Voxelizing mesh");

        self.voxelize_face_schedule(chunk_face_map);

        let voxelize_time = voxelize_time.elapsed();

        let empty_chunks = self
            .model
            .chunks
            .iter()
            .filter(|(_, chunk)| chunk.is_empty())
            .count();

        let total = face_to_chunk_map_time + voxelize_time;

        #[cfg(feature = "memory_stats")]
        {
            let interner = self.model.interner_stats();
            println!("Interner stats: {interner:#?}");
        }

        println!(
            "Done, {} chunks, empty: {empty_chunks}, face-to-chunk: {face_to_chunk_map_time:?}, voxelized: {voxelize_time:?}, total: {total:?}",
            self.model.chunks.len(),
        );
    }
}

// Include the package guide in Cargo's documentation tests.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
mod readme_examples {}

#[cfg(test)]
mod tests {
    //! Throughput-path integration with a small triangulated cube.
    use super::*;

    /// Twelve triangles enclose a cube within the first unit chunk.
    fn cube_mesh() -> Obj {
        Obj {
            vertices: vec![
                DVec3::new(0.0, 0.0, 0.0),
                DVec3::new(0.75, 0.0, 0.0),
                DVec3::new(0.75, 0.75, 0.0),
                DVec3::new(0.0, 0.75, 0.0),
                DVec3::new(0.0, 0.0, 0.75),
                DVec3::new(0.75, 0.0, 0.75),
                DVec3::new(0.75, 0.75, 0.75),
                DVec3::new(0.0, 0.75, 0.75),
            ],
            faces: vec![
                IVec3::new(1, 2, 3),
                IVec3::new(1, 3, 4),
                IVec3::new(5, 7, 6),
                IVec3::new(5, 8, 7),
                IVec3::new(1, 5, 6),
                IVec3::new(1, 6, 2),
                IVec3::new(2, 6, 7),
                IVec3::new(2, 7, 3),
                IVec3::new(3, 7, 8),
                IVec3::new(3, 8, 4),
                IVec3::new(4, 8, 5),
                IVec3::new(4, 5, 1),
            ],
            aabb: (DVec3::ZERO, DVec3::splat(0.75)),
            size: DVec3::splat(0.75),
        }
    }

    /// Internal scheduling must produce a populated destination chunk.
    #[test]
    fn immediate_voxelize_builds_and_consumes_its_internal_schedule() {
        let mut voxelizer = Voxelizer::empty(MaxDepth::new(3), 1.0, cube_mesh(), 64 * 1024 * 1024);

        voxelizer.voxelize();

        assert_eq!(voxelizer.model.chunks.len(), 1);
        assert!(
            voxelizer
                .model
                .chunks
                .values()
                .all(|chunk| !chunk.is_empty())
        );
    }
}
