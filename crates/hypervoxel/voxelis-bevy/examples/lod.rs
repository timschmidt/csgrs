//! Inspect a voxel sphere at successively coarser octree depths in a Bevy scene.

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
        render_asset::RenderAssetUsages,
    },
    window::PresentMode,
};
use bevy_egui::{EguiContexts, EguiPlugin, EguiPrimaryContextPass, egui};
use bevy_panorbit_camera::{PanOrbitCamera, PanOrbitCameraPlugin};

use bevy_screen_diagnostics::{
    ScreenDiagnosticsPlugin, ScreenEntityDiagnosticsPlugin, ScreenFrameDiagnosticsPlugin,
};
use voxelis::{
    Lod, MaxDepth, VoxInterner,
    spatial::{VoxOpsBatch, VoxOpsConfig, VoxOpsMesh, VoxOpsSpatial3D},
    utils::{mesh::MeshData, shapes::generate_sphere_batch},
    world::VoxChunk,
};

/// Six subdivisions give the full-resolution sphere 64 cells per axis.
const MAX_DEPTH: MaxDepth = MaxDepth::new(6);
/// Edge length of the displayed chunk in world units.
const CHUNK_SIZE: f32 = 1.28;

/// Voxel sphere and the Bevy asset shared by the scene and the resolution slider.
#[derive(Resource)]
struct World {
    /// Shared octree nodes referenced by the chunk root.
    interner: VoxInterner<i32>,
    /// Positioned chunk containing the integer-material sphere.
    chunk: VoxChunk<i32>,
    /// Handle replaced at startup and reused when the resolution changes.
    mesh: Handle<Mesh>,
}

/// Slider state, initially at full voxel resolution.
#[derive(Resource, Default)]
struct LodSettings {
    /// Number of tree levels omitted by the mesh generator.
    level: usize,
}

/// Create the voxel source and manage the Bevy asset that displays it.
impl World {
    /// Fill a centred radius-32 sphere in one chunk, using a 256 MiB node-pool budget.
    fn new() -> Self {
        let mut interner = VoxInterner::<i32>::with_memory_budget(1024 * 1024 * 256);

        let mut chunk = VoxChunk::with_position(CHUNK_SIZE, MAX_DEPTH, 0, 0, 0);

        let mut batch = chunk.create_batch();

        let voxels_per_axis = chunk.voxels_per_axis(Lod::new(0));

        let half_size = voxels_per_axis as i32 / 2;
        let center = IVec3::new(half_size, half_size, half_size);
        let radius = (voxels_per_axis / 2) as i32;
        let value = 1;

        generate_sphere_batch(&mut batch, center, radius, value);

        chunk.apply_batch(&mut interner, &batch);

        Self {
            interner,
            chunk,
            mesh: Handle::default(),
        }
    }

    /// Append local greedy quads for the selected resolution and log the resulting counts.
    fn generate_mesh_arrays(&self, mesh_data: &mut MeshData, lod: Lod) {
        let offset = Vec3::new(0.0, 0.0, 0.0);
        self.chunk
            .generate_greedy_mesh_arrays(&self.interner, mesh_data, offset, lod);
        println!(
            "vertices: {} normals: {} indices: {}",
            humanize_bytes::humanize_quantity!(mesh_data.vertices.len()),
            humanize_bytes::humanize_quantity!(mesh_data.normals.len()),
            humanize_bytes::humanize_quantity!(mesh_data.indices.len())
        );
    }

    /// Allocate the initial indexed triangle mesh and keep its handle for the scene.
    fn generate_mesh(&mut self, meshes: &mut ResMut<Assets<Mesh>>, lod: Lod) {
        let mut mesh_data = MeshData::default();

        self.generate_mesh_arrays(&mut mesh_data, lod);

        let mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_indices(Indices::U32(mesh_data.indices))
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, mesh_data.vertices)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, mesh_data.normals);

        self.mesh = meshes.add(mesh);
    }

    /// Replace the mesh at the existing handle so the entity observes the new resolution.
    fn regenerate_mesh(&mut self, meshes: &mut ResMut<Assets<Mesh>>, lod: Lod) {
        let mut mesh_data = MeshData::default();

        self.generate_mesh_arrays(&mut mesh_data, lod);

        let mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_indices(Indices::U32(mesh_data.indices))
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, mesh_data.vertices)
        .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, mesh_data.normals);

        meshes.insert(&self.mesh, mesh);
    }
}

/// Rebuild the mesh only when the slider changes. Propagate a missing egui context.
fn lod_ui(
    mut contexts: EguiContexts,
    mut lod_settings: ResMut<LodSettings>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut world: ResMut<World>,
) -> Result {
    egui::Window::new("LOD Settings").show(contexts.ctx_mut()?, |ui| {
        let response = ui.add(
            egui::Slider::new(&mut lod_settings.level, 0..=MAX_DEPTH.as_usize()).text("LOD Level"),
        );

        if response.changed() {
            world.regenerate_mesh(&mut meshes, Lod::new(lod_settings.level as u8));
            println!(
                "LOD Level: {} voxels per axis: {}",
                lod_settings.level,
                1 << (MAX_DEPTH.as_usize() - lod_settings.level)
            );
        }
    });

    Ok(())
}

/// Spawn the orbit camera, lighting and full-resolution sphere at its 3D chunk origin.
fn setup_world(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut world: ResMut<World>,
) {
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

    world.generate_mesh(&mut meshes, Lod::new(0));

    let world_position = world.chunk.world_position_3d();

    commands
        .spawn((
            Mesh3d(world.mesh.clone()),
            MeshMaterial3d(material.clone()),
            Transform::from_translation(world_position),
        ))
        .insert(Name::new("Chunk".to_string()));
}

/// Toggle the global wireframe overlay on each Space key press.
fn toggle_wireframe(
    mut wireframe_config: ResMut<WireframeConfig>,
    keyboard: Res<ButtonInput<KeyCode>>,
) {
    if keyboard.just_pressed(KeyCode::Space) {
        wireframe_config.global = !wireframe_config.global;
    }
}

/// Start the scene, resolution slider and frame diagnostics.
fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins.set(WindowPlugin {
                primary_window: Some(Window {
                    title: "LODyssey".to_string(),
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
        .insert_resource(World::new())
        .init_resource::<LodSettings>()
        .add_systems(Startup, setup_world)
        .add_systems(Update, toggle_wireframe)
        .add_systems(EguiPrimaryContextPass, lod_ui)
        .run();
}

/// Headless checks of the entities and display mesh created by the startup system.
#[cfg(test)]
mod tests {
    use super::*;

    /// A chunk away from the origin must retain its signed placement on all three axes.
    #[test]
    fn startup_places_the_render_mesh_at_the_chunk_origin() {
        use bevy::{ecs::system::RunSystemOnce, render::mesh::VertexAttributeValues};
        use voxelis::spatial::{VoxOpsBulkWrite, VoxOpsWrite};
        let mut interner = VoxInterner::with_memory_budget(8192);
        let mut chunk = VoxChunk::with_position(2.0, MaxDepth::new(1), -2, 3, 5);
        chunk.fill(&mut interner, 1);
        chunk.set(&mut interner, IVec3::ZERO, 0);
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, AssetPlugin::default()))
            .init_asset::<Image>()
            .init_asset::<Mesh>()
            .init_asset::<StandardMaterial>()
            .insert_resource(World {
                interner,
                chunk,
                mesh: Handle::default(),
            })
            .add_systems(Startup, setup_world);
        app.update();
        let world = app.world_mut();
        let mut chunks = world.query::<(&Mesh3d, &Transform)>();
        let (mesh, transform) = chunks.single(world).unwrap();
        assert_eq!(mesh.0, world.resource::<World>().mesh);
        assert_eq!(transform.translation, Vec3::new(-4.0, 6.0, 10.0));
        let handle = mesh.0.clone();
        let fine = world.resource::<Assets<Mesh>>().get(&handle).unwrap();
        let Some(VertexAttributeValues::Float32x3(vertices)) =
            fine.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            panic!("missing local positions")
        };
        assert!(vertices.contains(&[1.0; 3]));
        assert!(vertices.iter().flatten().all(|v| (0.0..=2.0).contains(v)));
        assert!(fine.indices().unwrap().len() > 36);

        world
            .run_system_once(
                |mut scene: ResMut<World>, mut meshes: ResMut<Assets<Mesh>>| {
                    scene.regenerate_mesh(&mut meshes, Lod::new(1));
                },
            )
            .unwrap();
        assert_eq!(world.resource::<World>().mesh, handle);
        let coarse = world.resource::<Assets<Mesh>>().get(&handle).unwrap();
        assert_eq!(coarse.indices().unwrap().len(), 36);
    }
}
