//! Compare two render meshes of one integer-material voxel chunk at the selected LOD.
//! Both assets use chunk-local positions. Entity transforms separate the previews.
//! The six boundary switches simulate occupied neighbors for the greedy mesh only.

use std::{f32::consts::PI, time::Duration};

#[cfg(feature = "trace_greedy_timings")]
use std::time::Instant;

use bevy::{
    core_pipeline::{
        Skybox,
        bloom::Bloom,
        experimental::taa::{TemporalAntiAliasPlugin, TemporalAntiAliasing},
        tonemapping::Tonemapping,
    },
    diagnostic::FrameTimeDiagnosticsPlugin,
    pbr::{
        DirectionalLightShadowMap, ScreenSpaceAmbientOcclusion,
        ScreenSpaceAmbientOcclusionQualityLevel, VolumetricFog,
        wireframe::{WireframeConfig, WireframePlugin},
    },
    prelude::*,
    render::{
        camera::TemporalJitter,
        mesh::{Indices, PrimitiveTopology},
        primitives::Aabb,
        render_asset::RenderAssetUsages,
    },
    window::PresentMode,
};
use bevy_egui::{EguiContexts, EguiPlugin, EguiPrimaryContextPass, egui};
use bevy_panorbit_camera::{PanOrbitCamera, PanOrbitCameraPlugin};

use bevy_screen_diagnostics::{
    ScreenDiagnosticsPlugin, ScreenEntityDiagnosticsPlugin, ScreenFrameDiagnosticsPlugin,
};
use egui_plot::format_number;
use voxelis::{
    Lod, MaxDepth, VoxInterner,
    spatial::{VoxOpsBatch, VoxOpsBulkWrite, VoxOpsChunkConfig, VoxOpsConfig, VoxOpsMesh},
    utils::{
        mesh::{MeshData, chunk_generate_greedy_mesh_arrays_ext},
        shapes,
    },
    world::VoxChunk,
};

#[cfg(feature = "trace_greedy_timings")]
use voxelis::utils::mesh::GreedyTimings;

/// Largest chunk depth selectable by the example.
const MAX_DEPTH: MaxDepth = MaxDepth::new(6);
/// World-space side length shared by all resolutions and both previews.
const CHUNK_SIZE: f32 = 1.28;

/// Voxel fixture written into the entire active chunk before meshing.
#[derive(Debug, Default, PartialEq, Eq)]
enum Shape {
    /// Fill every voxel with material one.
    Uniform,
    /// Include lattice sites within half the side length of the integer midpoint.
    Sphere,
    /// Fill sites of even coordinate-sum parity.
    Checkerboard,
    /// Fill the Cartesian lattice with step four along each axis.
    SparseFill,
    /// Fill a one-cell shell along all six cube boundaries.
    HollowCube,
    /// Fill sites with equal x, y and z coordinates.
    Diagonal,
    /// Sample one OpenSimplex2 height per horizontal column.
    TerrainSurface,
    #[default]
    /// Fill each column from zero through its sampled height.
    TerrainFull,
    /// Threshold normalized three-dimensional OpenSimplex2 samples.
    OpenSimplex3D,
}

/// Counts for the published triangle list and CPU time spent generating its arrays.
#[derive(Debug, Default)]
struct MeshStats {
    /// Number of position entries, including duplicates at face boundaries.
    vertices: usize,
    /// Number of indexed triangles in the Bevy mesh.
    triangles: usize,
    /// Elapsed wall time for CPU mesh-array generation, before Bevy asset construction.
    time: Duration,
}

/// One local chunk and the two Bevy mesh assets derived from its current root.
#[derive(Resource)]
struct MeshComparison {
    /// Shared node store retained across shape and depth changes.
    interner: VoxInterner<i32>,
    /// Occupied voxel sites in an origin-local cube of fixed world size.
    chunk: VoxChunk<i32>,
    /// Asset referenced by the left preview entity.
    naive_mesh: Handle<Mesh>,
    /// Asset referenced by the preview entity at the origin.
    greedy_mesh: Handle<Mesh>,
    /// Reusable position, normal and index buffers for exposed faces.
    naive_mesh_data: MeshData,
    /// Reusable buffers for the merged rectangular faces.
    greedy_mesh_data: MeshData,
    /// Measurements for the reference surface with empty exterior neighbors.
    naive_stats: MeshStats,
    /// Measurements after merging faces and applying selected boundary masks.
    greedy_stats: MeshStats,
    /// Last greedy generation’s instrumented stages and Bevy conversion time.
    #[cfg(feature = "trace_greedy_timings")]
    timings: GreedyTimings,
}

/// Selected source resolution, display coarsening and voxel fixture.
#[derive(Debug)]
struct GeneralSettings {
    /// Finest level of the active chunk, selectable from two through six.
    max_depth: MaxDepth,
    /// Levels omitted from both mesh extractions, bounded by the current depth.
    lod_level: u8,
    /// Pattern used when the chunk is regenerated.
    shape: Shape,
}

/// Overlays drawn in world space and global wireframe state.
#[derive(Debug)]
struct RenderSettings {
    /// Show the horizontal grid spaced in chunk widths.
    draw_grid: bool,
    /// Show the world coordinate frame.
    draw_axes: bool,
    /// Outline the fixed chunk bounds of both previews.
    draw_aabb: bool,
    /// Render all mesh entities in wireframe mode.
    draw_wireframe: bool,
}

/// Outside planes treated as occupied when extracting the greedy surface.
#[derive(Debug, Default)]
struct ClearFacesMask {
    /// Suppress boundary quads facing positive X.
    yz_pos: bool,
    /// Suppress boundary quads facing negative X.
    yz_neg: bool,
    /// Suppress boundary quads facing positive Y.
    xz_pos: bool,
    /// Suppress boundary quads facing negative Y.
    xz_neg: bool,
    /// Suppress boundary quads facing positive Z.
    xy_pos: bool,
    /// Suppress boundary quads facing negative Z.
    xy_neg: bool,
}

/// Frequency control for the horizontal noise field sampled from the origin.
#[derive(Debug)]
struct TerrainParams {
    /// Multiplier applied to world-space noise coordinates.
    scale: f32,
}

/// Sampling controls for three-dimensional OpenSimplex2 occupancy.
#[derive(Debug)]
struct NoiseParams {
    /// World-space offset added to each voxel sample before scaling.
    offset: Vec3,
    /// Multiplier applied to world-space noise coordinates.
    scale: f32,
    /// Include a site when its normalized noise meets or exceeds this value.
    threshold: f32,
}

/// Panel state consumed by the shape generators, meshers and rendering systems.
#[derive(Resource, Default, Debug)]
struct WorldSettings {
    /// Resolution and fixture shared by generation and meshing.
    general: GeneralSettings,
    /// Visible overlays and wireframe selection.
    render: RenderSettings,
    /// Exterior neighbors simulated for the greedy mesh only.
    clear_faces: ClearFacesMask,

    /// Shared sampling settings for both terrain modes.
    terrain_params: TerrainParams,
    /// Sampling settings for the thresholded volume.
    noise_params: NoiseParams,
}

impl GeneralSettings {
    /// Preserve the current coarsening level if the new tree supports it.
    fn set_depth(&mut self, depth: MaxDepth) {
        self.max_depth = depth;
        self.lod_level = self.lod_level.min(depth.max());
    }

    /// Read the offset shared by both preview meshers.
    fn lod(&self) -> Lod {
        Lod::new(self.lod_level)
    }
}

impl Default for GeneralSettings {
    /// Start with a 32-cell side, full resolution and filled terrain.
    fn default() -> Self {
        let max_depth = MaxDepth::new(5);

        Self {
            max_depth,
            lod_level: 0,
            shape: Shape::default(),
        }
    }
}

impl Default for RenderSettings {
    /// Show grid, axes and chunk bounds with solid meshes.
    fn default() -> Self {
        Self {
            draw_grid: true,
            draw_axes: true,
            draw_aabb: true,
            draw_wireframe: false,
        }
    }
}

impl Default for TerrainParams {
    /// Sample terrain at 26 times the voxel world coordinates.
    fn default() -> Self {
        Self { scale: 26.0 }
    }
}

impl Default for NoiseParams {
    /// Start at the origin with scale 183 and normalized threshold 0.51.
    fn default() -> Self {
        Self {
            offset: Vec3::ZERO,
            scale: 183.0,
            threshold: 0.51,
        }
    }
}

/// Replace the root with a single occupied material and report fill time.
fn generate_uniform(world: &mut MeshComparison) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_uniform");

    let now = std::time::Instant::now();
    world.chunk.fill(&mut world.interner, 1);
    let elapsed = now.elapsed();

    println!("[UNIFORM] Uniform generation took: {elapsed:.2?}");
}

/// Build and apply the clipped lattice ball at the chunk’s finest resolution.
fn generate_sphere(world: &mut MeshComparison) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_sphere");

    let voxels_per_axis = world.chunk.voxels_per_axis(Lod::new(0));
    let half_size = voxels_per_axis as i32 / 2;
    let center = IVec3::new(half_size, half_size, half_size);
    let radius = (voxels_per_axis / 2) as i32;
    let value = 1;

    let now = std::time::Instant::now();
    let batch = shapes::generate_sphere(&world.chunk, center, radius, value);
    let elapsed_batch = now.elapsed();

    world.chunk.clear(&mut world.interner);
    let now = std::time::Instant::now();
    world.chunk.apply_batch(&mut world.interner, &batch);
    let elapsed_apply = now.elapsed();

    println!(
        "[SPHERE] Batch generation took: {elapsed_batch:.2?}, Apply took: {elapsed_apply:.2?}"
    );
}

/// Replace the previous shape with the even-parity lattice sites.
fn generate_checkerboard(world: &mut MeshComparison) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_checkerboard");

    let now = std::time::Instant::now();
    let batch = shapes::generate_checkerboard(&world.chunk);
    let elapsed_batch = now.elapsed();

    world.chunk.clear(&mut world.interner);
    let now = std::time::Instant::now();
    world.chunk.apply_batch(&mut world.interner, &batch);
    let elapsed_apply = now.elapsed();

    println!(
        "[CHECKERBOARD] Batch generation took: {elapsed_batch:.2?}, Apply took: {elapsed_apply:.2?}"
    );
}

/// Replace the previous shape with material-one sites at four-voxel intervals.
fn generate_sparse_fill(world: &mut MeshComparison) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_sparse_fill");

    let now = std::time::Instant::now();
    let batch = shapes::generate_sparse_fill(&world.chunk);
    let elapsed_batch = now.elapsed();

    world.chunk.clear(&mut world.interner);
    let now = std::time::Instant::now();
    world.chunk.apply_batch(&mut world.interner, &batch);
    let elapsed_apply = now.elapsed();

    println!(
        "[SPARSE_FILL] Batch generation took: {elapsed_batch:.2?}, Apply took: {elapsed_apply:.2?}"
    );
}

/// Replace the previous shape with a one-voxel boundary shell.
fn generate_hollow_cube(world: &mut MeshComparison) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_hollow_cube");

    let now = std::time::Instant::now();
    let batch = shapes::generate_hollow_cube(&world.chunk);
    let elapsed_batch = now.elapsed();

    world.chunk.clear(&mut world.interner);
    let now = std::time::Instant::now();
    world.chunk.apply_batch(&mut world.interner, &batch);
    let elapsed_apply = now.elapsed();

    println!(
        "[HOLLOW_CUBE] Batch generation took: {elapsed_batch:.2?}, Apply took: {elapsed_apply:.2?}"
    );
}

/// Replace the previous shape with the main lattice diagonal.
fn generate_diagonal(world: &mut MeshComparison) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_diagonal");

    let now = std::time::Instant::now();
    let batch = shapes::generate_diagonal(&world.chunk);
    let elapsed_batch = now.elapsed();

    world.chunk.clear(&mut world.interner);
    let now = std::time::Instant::now();
    world.chunk.apply_batch(&mut world.interner, &batch);
    let elapsed_apply = now.elapsed();

    println!(
        "[DIAGONAL] Batch generation took: {elapsed_batch:.2?}, Apply took: {elapsed_apply:.2?}"
    );
}

/// Replace the shape with wrapped OpenSimplex2 height samples or their filled columns.
fn generate_terrain_surface(
    settings: &WorldSettings,
    world: &mut MeshComparison,
    surface_only: bool,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_terrain_surface");

    let now = std::time::Instant::now();
    let batch = shapes::generate_terrain(
        &world.chunk,
        world.chunk.voxel_size(Lod::new(0)),
        settings.terrain_params.scale,
        Vec3::ZERO,
        surface_only,
    );
    let elapsed_batch = now.elapsed();

    world.chunk.clear(&mut world.interner);
    let now = std::time::Instant::now();
    world.chunk.apply_batch(&mut world.interner, &batch);
    let elapsed_apply = now.elapsed();

    println!(
        "[TERRAIN] Batch generation took: {elapsed_batch:.2?}, Apply took: {elapsed_apply:.2?}"
    );
}

/// Replace the shape with thresholded three-dimensional OpenSimplex2 samples.
fn generate_noise_volume(settings: &WorldSettings, world: &mut MeshComparison) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_perlin_3d");

    let now = std::time::Instant::now();
    let batch = shapes::generate_perlin_3d(
        &world.chunk,
        world.chunk.voxel_size(Lod::new(0)),
        settings.noise_params.scale,
        settings.noise_params.offset,
        settings.noise_params.threshold,
    );
    let elapsed_batch = now.elapsed();

    world.chunk.clear(&mut world.interner);
    let now = std::time::Instant::now();
    world.chunk.apply_batch(&mut world.interner, &batch);
    let elapsed_apply = now.elapsed();

    println!(
        "[PERLIN_3D] Batch generation took: {elapsed_batch:.2?}, Apply took: {elapsed_apply:.2?}"
    );
}

/// Rebuild the selected pattern at full resolution, independently of display LOD.
fn generate_shape(settings: &WorldSettings, world: &mut MeshComparison) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("generate_shape");

    match settings.general.shape {
        Shape::Uniform => generate_uniform(world),
        Shape::Sphere => generate_sphere(world),
        Shape::Checkerboard => generate_checkerboard(world),
        Shape::SparseFill => generate_sparse_fill(world),
        Shape::HollowCube => generate_hollow_cube(world),
        Shape::Diagonal => generate_diagonal(world),
        Shape::TerrainSurface => generate_terrain_surface(settings, world, true),
        Shape::TerrainFull => generate_terrain_surface(settings, world, false),
        Shape::OpenSimplex3D => generate_noise_volume(settings, world),
    }
}

impl MeshComparison {
    /// Create the origin chunk at the selected depth, generate its fixture, and give its node pools a 256 MiB budget.
    /// Mesh buffers, pattern tables and release scratch are additional allocations.
    fn new(settings: &WorldSettings) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("MeshComparison::new");

        let interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 256);

        let chunk = VoxChunk::with_position(CHUNK_SIZE, settings.general.max_depth, 0, 0, 0);

        let mut world = Self {
            interner,
            chunk,
            naive_mesh: Handle::default(),
            greedy_mesh: Handle::default(),
            naive_mesh_data: MeshData::default(),
            greedy_mesh_data: MeshData::default(),
            naive_stats: MeshStats::default(),
            greedy_stats: MeshStats::default(),
            #[cfg(feature = "trace_greedy_timings")]
            timings: GreedyTimings::default(),
        };

        generate_shape(settings, &mut world);

        world
    }

    /// Report the side length of the active chunk grid sampled by both meshers.
    fn lod_status(&self, lod: Lod) -> String {
        format!(
            "LOD Level: {lod} voxels per axis: {}",
            self.chunk.voxels_per_axis(lod)
        )
    }

    /// Release the old root and install an empty chunk at the new depth before regeneration.
    fn replace_chunk(&mut self, settings: &WorldSettings) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("MeshComparison::replace_chunk");

        self.chunk.clear(&mut self.interner);
        self.chunk = VoxChunk::with_position(CHUNK_SIZE, settings.general.max_depth, 0, 0, 0);
    }

    /// Extract the reference mesh and record its counts. Startup registers the asset. Later calls replace it at the same handle.
    fn generate_naive_mesh(&mut self, meshes: &mut Assets<Mesh>, lod: Lod, first_time: bool) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("MeshComparison::generate_naive_mesh");

        let offset = Vec3::new(0.0, 0.0, 0.0);

        self.naive_mesh_data.clear();

        let now = std::time::Instant::now();
        self.chunk.generate_naive_mesh_arrays(
            &self.interner,
            &mut self.naive_mesh_data,
            offset,
            lod,
        );
        self.naive_stats.time = now.elapsed();

        println!(
            "[NAIVE] Mesh generation took: {:.2?}",
            self.naive_stats.time
        );

        self.naive_stats.vertices = self.naive_mesh_data.vertices.len();

        println!(
            "[NAIVE] vertices: {} normals: {} indices: {}",
            humanize_bytes::humanize_quantity!(self.naive_mesh_data.vertices.len()),
            humanize_bytes::humanize_quantity!(self.naive_mesh_data.normals.len()),
            humanize_bytes::humanize_quantity!(self.naive_mesh_data.indices.len())
        );

        let naive_mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_indices(Indices::U32(self.naive_mesh_data.indices.clone()))
        .with_inserted_attribute(
            Mesh::ATTRIBUTE_POSITION,
            self.naive_mesh_data.vertices.clone(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.naive_mesh_data.normals.clone());

        self.naive_stats.triangles = naive_mesh.triangles().unwrap().count();

        if !first_time {
            meshes.insert(self.naive_mesh.id(), naive_mesh);
        } else {
            self.naive_mesh = meshes.add(naive_mesh);
        }
    }

    /// Extract merged faces with the selected exterior occupancy. Record mesh-array time separately from converting the arrays to a Bevy asset.
    fn generate_greedy_mesh(
        &mut self,
        settings: &WorldSettings,
        meshes: &mut Assets<Mesh>,
        lod: Lod,
        first_time: bool,
    ) {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("MeshComparison::generate_greedy_mesh");

        #[cfg(feature = "trace_greedy_timings")]
        {
            self.timings.reset();
        }

        self.greedy_mesh_data.clear();

        let offset = Vec3::new(0.0, 0.0, 0.0);
        let external = [
            settings.clear_faces.yz_pos,
            settings.clear_faces.yz_neg,
            settings.clear_faces.xz_pos,
            settings.clear_faces.xz_neg,
            settings.clear_faces.xy_pos,
            settings.clear_faces.xy_neg,
        ];

        let now = std::time::Instant::now();

        chunk_generate_greedy_mesh_arrays_ext(
            &self.chunk,
            &self.interner,
            &mut self.greedy_mesh_data,
            offset,
            lod,
            external,
            #[cfg(feature = "trace_greedy_timings")]
            &mut self.timings,
        );
        self.greedy_stats.time = now.elapsed();

        println!(
            "[GREEDY] Mesh generation took: {:.2?}",
            self.greedy_stats.time
        );

        self.greedy_stats.vertices = self.greedy_mesh_data.vertices.len();

        println!(
            "[GREEDY] vertices: {} normals: {} indices: {}",
            humanize_bytes::humanize_quantity!(self.greedy_mesh_data.vertices.len()),
            humanize_bytes::humanize_quantity!(self.greedy_mesh_data.normals.len()),
            humanize_bytes::humanize_quantity!(self.greedy_mesh_data.indices.len())
        );

        #[cfg(feature = "trace_greedy_timings")]
        let now = Instant::now();

        let greedy_mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_indices(Indices::U32(self.greedy_mesh_data.indices.clone()))
        .with_inserted_attribute(
            Mesh::ATTRIBUTE_POSITION,
            self.greedy_mesh_data.vertices.clone(),
        )
        .with_inserted_attribute(
            Mesh::ATTRIBUTE_NORMAL,
            self.greedy_mesh_data.normals.clone(),
        );

        #[cfg(feature = "trace_greedy_timings")]
        {
            self.timings.bevy_mesh = now.elapsed();
            self.timings.sum();

            println!("timings: {:?}", self.timings);
        }

        self.greedy_stats.triangles = greedy_mesh.triangles().unwrap().count();

        if !first_time {
            meshes.insert(self.greedy_mesh.id(), greedy_mesh);
        } else {
            self.greedy_mesh = meshes.add(greedy_mesh);
        }
    }
}

/// Edit the noise offset in world units and report whether any coordinate changed.
fn vec3_editor(ui: &mut egui::Ui, label: &str, vec: &mut Vec3) -> bool {
    let mut changed = false;
    ui.group(|ui| {
        ui.label(label);
        ui.horizontal(|ui| {
            changed |= ui
                .add(egui::DragValue::new(&mut vec.x).prefix("X: ").speed(0.1))
                .changed();
            changed |= ui
                .add(egui::DragValue::new(&mut vec.y).prefix("Y: ").speed(0.1))
                .changed();
            changed |= ui
                .add(egui::DragValue::new(&mut vec.z).prefix("Z: ").speed(0.1))
                .changed();
        });
    });

    changed
}

/// Draw only controls consumed by the selected generator. Reset restores that
/// generator’s sampling defaults and requests one rebuild.
fn shape_controls(ui: &mut egui::Ui, settings: &mut WorldSettings) -> bool {
    let mut changed = false;
    match settings.general.shape {
        Shape::TerrainSurface | Shape::TerrainFull => {
            if ui
                .add(
                    egui::Slider::new(&mut settings.terrain_params.scale, 0.01..=256.0)
                        .text("Scale"),
                )
                .changed()
            {
                changed = true;
            }
            if ui.button("Reset Params").clicked() {
                settings.terrain_params = TerrainParams::default();
                changed = true;
            }
        }
        Shape::OpenSimplex3D => {
            changed |= vec3_editor(ui, "Offset", &mut settings.noise_params.offset);
            changed |= ui
                .add(
                    egui::Slider::new(&mut settings.noise_params.scale, 0.01..=256.0).text("Scale"),
                )
                .changed();
            changed |= ui
                .add(
                    egui::Slider::new(&mut settings.noise_params.threshold, 0.001..=1.0)
                        .text("Threshold"),
                )
                .changed();
            if ui.button("Reset Params").clicked() {
                settings.noise_params = NoiseParams::default();
                changed = true;
            }
        }
        _ => {}
    }

    changed
}

/// Signed percentage of naive triangles saved. An empty baseline has no percentage.
fn triangle_reduction(naive: usize, greedy: usize) -> Option<f64> {
    (naive != 0).then(|| 100.0 * (naive as f64 - greedy as f64) / naive as f64)
}

/// Update controls, regenerate the selected fixture when needed, then republish both meshes. Propagate an unavailable primary egui context.
fn world_ui(
    mut contexts: EguiContexts,
    mut settings: ResMut<WorldSettings>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut world: ResMut<MeshComparison>,
) -> Result {
    egui::Window::new("World Settings").show(contexts.ctx_mut()?, |ui| {
        ui.vertical_centered(|ui| {
            ui.heading("Mesh Statistics");
        });

        ui.columns(3, |columns| {
            columns[0].label("");
            columns[0].label("Vertices");
            columns[0].label("Triangles");
            columns[0].label("Mesh array time");
            columns[0].separator();
            columns[0].label("Triangle reduction").on_hover_text(
                "Relative to the naive mesh. Suppressed boundary faces count toward the reduction.",
            );

            columns[1].label("Naive");
            columns[1].label(format_number(world.naive_stats.vertices as f64, 1));
            columns[1].label(format_number(world.naive_stats.triangles as f64, 1));
            columns[1].label(format!("{:.2?}", world.naive_stats.time));
            columns[1].separator();
            columns[1].label("");

            columns[2].label("Greedy");
            columns[2].label(format_number(world.greedy_stats.vertices as f64, 1));
            columns[2].label(format_number(world.greedy_stats.triangles as f64, 1));
            columns[2].label(format!("{:.2?}", world.greedy_stats.time));
            columns[2].separator();
            match triangle_reduction(world.naive_stats.triangles, world.greedy_stats.triangles) {
                Some(percent) => {
                    let color = if percent < 0.0 {
                        egui::Color32::RED
                    } else if percent > 0.0 {
                        egui::Color32::GREEN
                    } else {
                        egui::Color32::YELLOW
                    };
                    columns[2].colored_label(color, format!("{percent:.1}%"));
                }
                None => {
                    columns[2].label("N/A");
                }
            }
        });

        ui.separator();

        #[cfg(feature = "trace_greedy_timings")]
        ui.collapsing("Detailed Timings", |ui| {
            ui.columns(2, |columns| {
                columns[0].label("Builder Default");
                columns[1].label(format!("{:.1?}", world.timings.builder_default));
                columns[0].label("Filling External");
                columns[1].label(format!("{:.1?}", world.timings.filling_external));
                columns[0].label("Generate Occupancy Masks");
                columns[1].label(format!("{:.1?}", world.timings.generate_occupancy_masks));
                columns[0].label("Build Occupancy Masks");
                columns[1].label(format!("{:.1?}", world.timings.build_occupancy_masks));
                columns[0].label("Enclosed");
                columns[1].label(format!("{:.1?}", world.timings.enclosed));
                columns[0].label("Prep");
                columns[1].label(format!("{:.1?}", world.timings.prep));
                columns[0].label("Phase 1");
                columns[1].label(format!("{:.1?}", world.timings.phase_1));
                columns[0].label("Phase 3");
                columns[1].label(format!("{:.1?}", world.timings.phase_3));
                columns[0].label("Bevy Mesh");
                columns[1].label(format!("{:.1?}", world.timings.bevy_mesh));
                columns[0].label("Sum of recorded stages");
                columns[1].label(format!("{:.1?}", world.timings.total));
            });
        });

        let mut shape_changed = false;
        let mut mesh_changed = false;

        ui.collapsing("Render Settings", |ui| {
            ui.columns(4, |columns| {
                columns[0].checkbox(&mut settings.render.draw_axes, "Axes");
                columns[1].checkbox(&mut settings.render.draw_grid, "Grid");
                columns[2].checkbox(&mut settings.render.draw_aabb, "AABB");
                columns[3].checkbox(&mut settings.render.draw_wireframe, "Wireframe");
            });
        });

        ui.collapsing("Greedy Mesh Settings", |ui| {
            ui.columns(3, |columns| {
                mesh_changed |= columns[0]
                    .checkbox(&mut settings.clear_faces.yz_pos, "YZ+")
                    .changed();
                mesh_changed |= columns[0]
                    .checkbox(&mut settings.clear_faces.yz_neg, "YZ-")
                    .changed();
                mesh_changed |= columns[1]
                    .checkbox(&mut settings.clear_faces.xz_pos, "XZ+")
                    .changed();
                mesh_changed |= columns[1]
                    .checkbox(&mut settings.clear_faces.xz_neg, "XZ-")
                    .changed();
                mesh_changed |= columns[2]
                    .checkbox(&mut settings.clear_faces.xy_pos, "XY+")
                    .changed();
                mesh_changed |= columns[2]
                    .checkbox(&mut settings.clear_faces.xy_neg, "XY-")
                    .changed();
            });
        });

        let mut depth = settings.general.max_depth.max();
        let response = ui.add(egui::Slider::new(&mut depth, 2..=MAX_DEPTH.max()).text("Max Depth"));

        if response.changed() {
            settings.general.set_depth(MaxDepth::new(depth));
            world.replace_chunk(&settings);
            shape_changed = true;

            println!(
                "Max Depth: {} voxels per axis: {}",
                depth,
                world.chunk.voxels_per_axis(Lod::new(0))
            );
        }

        let max_depth = settings.general.max_depth.max();

        let response = ui.add(
            egui::Slider::new(&mut settings.general.lod_level, 0..=max_depth).text("LOD Level"),
        );

        if response.changed() {
            mesh_changed = true;
            println!("{}", world.lod_status(settings.general.lod()));
        }

        let response = egui::ComboBox::from_label("Shape")
            .selected_text(format!("{:?}", settings.general.shape))
            .show_ui(ui, |ui| {
                let mut changed = false;
                changed |= ui
                    .selectable_value(&mut settings.general.shape, Shape::Uniform, "Uniform")
                    .changed();
                changed |= ui
                    .selectable_value(&mut settings.general.shape, Shape::Sphere, "Sphere")
                    .changed();
                changed |= ui
                    .selectable_value(
                        &mut settings.general.shape,
                        Shape::Checkerboard,
                        "Checkerboard",
                    )
                    .changed();
                changed |= ui
                    .selectable_value(
                        &mut settings.general.shape,
                        Shape::SparseFill,
                        "Sparse Fill",
                    )
                    .changed();
                changed |= ui
                    .selectable_value(
                        &mut settings.general.shape,
                        Shape::HollowCube,
                        "Hollow Cube",
                    )
                    .changed();
                changed |= ui
                    .selectable_value(&mut settings.general.shape, Shape::Diagonal, "Diagonal")
                    .changed();
                changed |= ui
                    .selectable_value(
                        &mut settings.general.shape,
                        Shape::TerrainSurface,
                        "Terrain Surface",
                    )
                    .changed();
                changed |= ui
                    .selectable_value(
                        &mut settings.general.shape,
                        Shape::TerrainFull,
                        "Terrain Full",
                    )
                    .changed();
                changed |= ui
                    .selectable_value(
                        &mut settings.general.shape,
                        Shape::OpenSimplex3D,
                        "OpenSimplex2 3D",
                    )
                    .changed();

                changed
            });

        shape_changed |= response.inner.unwrap_or_default();

        shape_changed |= shape_controls(ui, &mut settings);

        ui.separator();

        ui.horizontal(|ui| {
            shape_changed |= ui.button("Generate Shape").clicked();
            mesh_changed |= ui.button("Generate Mesh").clicked();
        });

        if shape_changed {
            println!("Shape changed to: {:?}", settings.general.shape);
            generate_shape(&settings, &mut world);
            mesh_changed = true;
        }

        if mesh_changed {
            let lod = settings.general.lod();
            world.generate_naive_mesh(&mut meshes, lod, false);
            world.generate_greedy_mesh(&settings, &mut meshes, lod, false);
        }
    });

    Ok(())
}

/// Draw the selected grid, coordinate axes and chunk outlines in preview world coordinates.
fn draw_axes(mut gizmos: Gizmos, settings: Res<WorldSettings>) {
    if settings.render.draw_axes {
        gizmos.axes(Transform::from_xyz(0.0, 0.01, 0.0), 2.0 * CHUNK_SIZE);
    }
    if settings.render.draw_grid {
        gizmos
            .grid(
                Quat::from_rotation_x(PI / 2.),
                UVec2::splat(10),
                Vec2::new(CHUNK_SIZE, CHUNK_SIZE),
                LinearRgba::gray(0.65),
            )
            .outer_edges();
    }
    if settings.render.draw_aabb {
        gizmos.cuboid(
            Transform::from_xyz(CHUNK_SIZE / 2.0, CHUNK_SIZE / 2.0, CHUNK_SIZE / 2.0)
                .with_scale(Vec3::splat(CHUNK_SIZE)),
            LinearRgba::WHITE,
        );
        gizmos.cuboid(
            Transform::from_xyz(
                -(2.0 * CHUNK_SIZE) + CHUNK_SIZE / 2.0,
                CHUNK_SIZE / 2.0,
                CHUNK_SIZE / 2.0,
            )
            .with_scale(Vec3::splat(CHUNK_SIZE)),
            LinearRgba::WHITE,
        );
    }
}

/// Install the camera and light and publish side-by-side mesh entities with chunk-wide culling bounds.
fn setup_world(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    settings: Res<WorldSettings>,
    mut world: ResMut<MeshComparison>,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("setup_world");

    commands.spawn((
        DirectionalLight {
            color: Color::srgb(0.98, 0.95, 0.82),
            shadows_enabled: true,
            illuminance: 6_000.,
            ..default()
        },
        Transform::from_xyz(0.0, 0.0, 0.0).looking_at(Vec3::new(-0.15, -0.05, 0.25), Vec3::Y),
    ));

    commands
        .spawn((
            Camera3d::default(),
            Camera {
                hdr: true,
                ..default()
            },
            Msaa::Off,
            Transform::from_xyz(2.2716377, 1.2876732, 3.9676127)
                .looking_at(Vec3::new(0., 1., 0.), Vec3::Y),
            TemporalJitter::default(),
            PanOrbitCamera::default(),
        ))
        .insert(Tonemapping::TonyMcMapface)
        .insert(Bloom::default())
        .insert(Skybox {
            image: asset_server.load("environment_maps/pisa_specular_rgb9e5_zstd.ktx2"),
            brightness: 1000.0,
            ..default()
        })
        .insert(VolumetricFog {
            ambient_intensity: 0.1,
            ..default()
        })
        .insert(ScreenSpaceAmbientOcclusion {
            quality_level: ScreenSpaceAmbientOcclusionQualityLevel::Ultra,
            ..default()
        })
        .insert(TemporalAntiAliasing::default());

    let material = materials.add(StandardMaterial {
        base_color: Color::from(bevy::color::palettes::tailwind::AMBER_700),
        perceptual_roughness: 1.0,
        reflectance: 0.0,
        thickness: 0.1,
        ior: 1.46,
        ..default()
    });

    world.generate_naive_mesh(&mut meshes, settings.general.lod(), true);
    world.generate_greedy_mesh(&settings, &mut meshes, settings.general.lod(), true);

    let naive_pos = Vec3::new(-2.0 * CHUNK_SIZE, 0.0, 0.0);
    let greedy_pos = Vec3::new(0.0, 0.0, 0.0);

    commands
        .spawn((
            Mesh3d(world.naive_mesh.clone()),
            Aabb::from_min_max(Vec3::ZERO, Vec3::splat(CHUNK_SIZE)),
            MeshMaterial3d(material.clone()),
            Transform::from_translation(naive_pos),
        ))
        .insert(Name::new("Naive Chunk".to_string()));
    commands
        .spawn((
            Mesh3d(world.greedy_mesh.clone()),
            Aabb::from_min_max(Vec3::ZERO, Vec3::splat(CHUNK_SIZE)),
            MeshMaterial3d(material.clone()),
            Transform::from_translation(greedy_pos),
        ))
        .insert(Name::new("Greedy Chunk".to_string()));
}

/// Apply the panel setting globally and toggle it on a fresh Space press.
fn toggle_wireframe(
    mut wireframe_config: ResMut<WireframeConfig>,
    mut settings: ResMut<WorldSettings>,
    keyboard: Res<ButtonInput<KeyCode>>,
) {
    if keyboard.just_pressed(KeyCode::Space) {
        settings.render.draw_wireframe = !settings.render.draw_wireframe;
    }

    if wireframe_config.global != settings.render.draw_wireframe {
        wireframe_config.global = settings.render.draw_wireframe;
    }
}

/// Mark the end of a rendered application frame when Tracy instrumentation is enabled.
fn tracy_mark_frame() {
    #[cfg(feature = "tracy")]
    tracy_client::frame_mark();
}

/// Launch the desktop comparison with filled terrain and both meshes at full resolution.
fn main() {
    #[cfg(feature = "tracy")]
    tracy_client::Client::start();
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("main");

    let settings = WorldSettings::default();
    App::new()
        .add_plugins((
            DefaultPlugins.set(WindowPlugin {
                primary_window: Some(Window {
                    title: "Greedy Meshing".to_string(),
                    present_mode: PresentMode::AutoNoVsync,
                    ..default()
                }),
                ..default()
            }),
            TemporalAntiAliasPlugin,
            EguiPlugin::default(),
            PanOrbitCameraPlugin,
            WireframePlugin::default(),
            FrameTimeDiagnosticsPlugin::default(),
            ScreenDiagnosticsPlugin::default(),
            ScreenFrameDiagnosticsPlugin,
            ScreenEntityDiagnosticsPlugin,
        ))
        .insert_resource(ClearColor(Color::from(
            bevy::color::palettes::tailwind::BLUE_300,
        )))
        .insert_resource(DirectionalLightShadowMap { size: 8192 })
        .insert_resource(MeshComparison::new(&settings))
        .insert_resource(settings)
        .add_systems(Startup, setup_world)
        .add_systems(Update, (toggle_wireframe, draw_axes))
        .add_systems(EguiPrimaryContextPass, world_ui)
        .add_systems(Last, tracy_mark_frame)
        .run();
}

#[cfg(test)]
#[path = "greedy_meshing/tests.rs"]
mod tests;
