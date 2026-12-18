//! Display a VTM model as a binary32 triangle mesh at the requested voxel resolution.

use std::{ffi::OsString, path::PathBuf};
use std::{fs::File, io::BufReader, time::Instant};

use bevy::color::palettes;
use bevy::core_pipeline::Skybox;
use bevy::core_pipeline::bloom::Bloom;
use bevy::core_pipeline::experimental::taa::{TemporalAntiAliasPlugin, TemporalAntiAliasing};
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::ecs::component::{Mutable, StorageType};
use bevy::pbr::wireframe::{WireframeConfig, WireframePlugin};
use bevy::pbr::{
    ScreenSpaceAmbientOcclusion, ScreenSpaceAmbientOcclusionQualityLevel, VolumetricFog,
};
use bevy::render::camera::TemporalJitter;
use bevy::{diagnostic::FrameTimeDiagnosticsPlugin, prelude::*, window::PresentMode};
use bevy_egui::EguiPlugin;
use bevy_panorbit_camera::{PanOrbitCamera, PanOrbitCameraPlugin};

use bevy_screen_diagnostics::{
    ScreenDiagnosticsPlugin, ScreenEntityDiagnosticsPlugin, ScreenFrameDiagnosticsPlugin,
};
use voxelis::{
    Lod,
    io::import::{VtmReadOptions, read_vtm},
    utils::mesh::MeshData,
    world::VoxModel,
};

/// Install the model preview at startup and poll for wireframe changes each frame.
struct GamePlugin;

/// Identify the model surface separately from the ground plane. One
/// entity carries the mesh for all occupied chunks at the selected LOD.
struct ModelMesh;

/// The marker requires no other components and uses Bevy's default
/// entity cloning policy. Scene setup attaches the mesh and material.
impl Component for ModelMesh {
    /// Store the marker in the entity table with its render components.
    const STORAGE_TYPE: StorageType = StorageType::Table;

    /// Permit mutable queries even though the marker has no payload.
    type Mutability = Mutable;
}

/// Imported integer-material voxel model retained in the app after mesh generation.
#[derive(Resource)]
struct ModelResource(
    /// Decoded chunks and their shared node interner.
    VoxModel<i32>,
);

/// Resolution used for the startup mesh.
#[derive(Resource)]
struct ModelSettings {
    /// Levels to omit from each chunk, saturating at one cell per chunk.
    lod: Lod,
}

/// Schedule the scene once and retain the keyboard and profiling systems for each frame.
impl Plugin for GamePlugin {
    /// Register startup, keyboard input and optional Tracy frame markers.
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup);
        app.add_systems(Update, toggle_wireframe);
        #[cfg(feature = "tracy")]
        app.add_systems(Last, tracy_mark_frame);
    }
}

/// Mark the end of a Bevy update in the active Tracy capture.
#[cfg(feature = "tracy")]
fn tracy_mark_frame() {
    tracy_client::frame_mark();
}

/// Mesh occupied cells under a shared interner read lock. Place the model mesh, ground,
/// lighting and orbit camera in the scene and report the sizes of the uploaded arrays.
fn setup(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    model: Res<ModelResource>,
    model_settings: Res<ModelSettings>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("setup");

    let model = &model.0;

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

    commands.spawn((
        Text::new("Press space to toggle wireframes"),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(12.0),
            left: Val::Px(12.0),
            ..default()
        },
    ));

    let ground_material = materials.add(StandardMaterial {
        base_color: Color::from(palettes::css::GRAY),
        perceptual_roughness: 0.7,
        reflectance: 0.4,
        ..default()
    });

    let now = Instant::now();

    println!("Generating meshes...");

    let mut mesh_data = MeshData::default();
    model.generate_greedy_mesh_arrays(model_settings.lod, &mut mesh_data);

    let total_vertices = mesh_data.vertices.len();
    let total_indices = mesh_data.indices.len();
    let total_normals = mesh_data.normals.len();

    let mesh = Mesh::new(
        bevy::render::mesh::PrimitiveTopology::TriangleList,
        bevy::render::render_asset::RenderAssetUsages::RENDER_WORLD,
    )
    .with_inserted_indices(bevy::render::mesh::Indices::U32(mesh_data.indices))
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, mesh_data.vertices)
    .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, mesh_data.normals);

    let mesh = meshes.add(mesh);

    let mesh_material = materials.add(StandardMaterial {
        base_color: Color::srgba_u8(191, 157, 133, 255),
        perceptual_roughness: 1.0,
        reflectance: 0.0,
        ..default()
    });

    commands
        .spawn((Mesh3d(mesh), MeshMaterial3d(mesh_material.clone())))
        .insert(ModelMesh);

    println!(
        " Vertices: {}",
        humanize_bytes::humanize_quantity!(total_vertices),
    );
    println!(
        " Normals: {}",
        humanize_bytes::humanize_quantity!(total_normals),
    );
    println!(
        " Indices: {}",
        humanize_bytes::humanize_quantity!(total_indices),
    );

    println!("Generating meshes took {:?}", now.elapsed());

    commands.spawn((
        Mesh3d(
            meshes.add(
                Plane3d::default()
                    .mesh()
                    .size(250.0, 250.0)
                    .subdivisions(32),
            ),
        ),
        MeshMaterial3d(ground_material),
    ));
}

/// Toggle global wireframe rendering on each Space key press.
fn toggle_wireframe(
    mut wireframe_config: ResMut<WireframeConfig>,
    keyboard: Res<ButtonInput<KeyCode>>,
) {
    if keyboard.just_pressed(KeyCode::Space) {
        wireframe_config.global = !wireframe_config.global;
    }
}

/// Report the positional argument order for missing input or extra arguments.
const USAGE: &str = "Usage: vtm-viewer <input.vtm> [chunk_size_in_m] [lod]";

/// Preserve the native path and accept at most two options. The chunk
/// edge must be positive and finite in binary32. The LOD must fit in a
/// byte. Defaults are 1.28 metres and full resolution.
fn arguments(
    mut args: impl Iterator<Item = OsString>,
) -> Result<(PathBuf, f32, Lod), &'static str> {
    let input = args.next().ok_or(USAGE)?;
    let chunk_size = match args.next() {
        Some(arg) => arg
            .to_str()
            .and_then(|s| s.parse::<f32>().ok())
            .filter(|s| s.is_finite() && *s > 0.0)
            .ok_or("chunk size must be positive and finite")?,
        None => 1.28,
    };
    let lod = match args.next() {
        Some(arg) => arg
            .to_str()
            .and_then(|s| s.parse::<u8>().ok())
            .ok_or("LOD must be an integer from 0 through 255")?,
        None => 0,
    };
    if args.next().is_some() {
        return Err(USAGE);
    }
    Ok((input.into(), chunk_size, Lod::new(lod)))
}

/// Override the stored chunk size, decode signed 32-bit voxel materials, then run the
/// interactive viewer. The 4 GiB budget covers interner nodes. File, checksum and payload
/// errors return before graphics initialization.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    #[cfg(feature = "tracy")]
    tracy_client::Client::start();

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("vtm-viewer");

    let (input, chunk_world_size, lod) = arguments(std::env::args_os().skip(1))?;
    let memory_budget = usize::try_from(4_u64 << 30)
        .map_err(|_| "the 4 GiB interner budget exceeds the host address width")?;
    println!("Using LOD level {lod}");

    println!("Opening VTM model {}", input.display());
    let options = VtmReadOptions {
        target_chunk_world_size: Some(chunk_world_size),
        ..Default::default()
    };
    let model = read_vtm(BufReader::new(File::open(input)?), memory_budget, options)?;

    #[cfg(feature = "memory_stats")]
    {
        let interner = model.interner_stats();
        println!("Interner stats: {interner:#?}");
    }

    App::new()
        .add_plugins((
            DefaultPlugins.set(WindowPlugin {
                primary_window: Some(Window {
                    title: "VoxTreeModel Viewer".to_string(),
                    present_mode: PresentMode::Immediate,
                    ..default()
                }),
                ..default()
            }),
            TemporalAntiAliasPlugin,
            EguiPlugin::default(),
            GamePlugin,
            PanOrbitCameraPlugin,
            WireframePlugin::default(),
            FrameTimeDiagnosticsPlugin::default(),
            ScreenDiagnosticsPlugin::default(),
            ScreenFrameDiagnosticsPlugin,
            ScreenEntityDiagnosticsPlugin,
        ))
        .insert_resource(ClearColor(Color::Srgba(Srgba {
            red: 0.02,
            green: 0.02,
            blue: 0.02,
            alpha: 1.0,
        })))
        .insert_resource(ModelResource(model))
        .insert_resource(ModelSettings { lod })
        .run();

    println!("Exiting...");
    Ok(())
}

/// Startup argument contracts checked before asset or graphics initialization.
#[cfg(test)]
mod tests {
    use super::*;

    /// Defaults override the file's stored chunk size. Offsets above the tree depth remain
    /// representable and the chunk traversal selects its coarsest resolution.
    #[test]
    fn preview_scale_and_lod() {
        let parse = |args: &[&str]| arguments(args.iter().map(OsString::from));
        assert_eq!(
            parse(&["part.vtm"]).unwrap(),
            ("part.vtm".into(), 1.28, Lod::new(0))
        );
        assert_eq!(
            parse(&["part.vtm", "0.125", "255"]).unwrap(),
            ("part.vtm".into(), 0.125, Lod::new(255))
        );
        assert!(parse(&[]).is_err());
        for scale in ["0", "-0.0", "-1", "inf", "NaN", "1e80", "metres"] {
            assert_eq!(
                parse(&["part.vtm", scale]),
                Err("chunk size must be positive and finite")
            );
        }
        for lod in ["-1", "256", "1.5"] {
            assert_eq!(
                parse(&["part.vtm", "1", lod]),
                Err("LOD must be an integer from 0 through 255")
            );
        }
    }
    /// Preserve the input path bytes independently of decimal option parsing.
    #[cfg(unix)]
    #[test]
    fn native_paths_do_not_require_utf8() {
        use std::os::unix::ffi::OsStringExt;
        let path = OsString::from_vec(b"part-\xff.vtm".to_vec());
        let (input, _, _) = arguments([path.clone()].into_iter()).unwrap();
        assert_eq!(input.as_os_str(), path);
    }

    /// Register the marker alone to check its storage, mutation and
    /// cloning policy and ensure that it introduces no required components.
    #[test]
    fn model_marker_has_no_scene_dependencies() {
        use bevy::ecs::component::ComponentCloneBehavior;

        let mut world = World::new();
        let id = world.register_component::<ModelMesh>();
        let info = world.components().get_info(id).unwrap();
        assert_eq!(info.layout().size(), 0);
        assert_eq!(info.storage_type(), StorageType::Table);
        assert!(info.mutable());
        assert!(matches!(
            info.clone_behavior(),
            ComponentCloneBehavior::Default
        ));
        assert_eq!(info.required_components().iter_ids().count(), 0);
    }

    /// Read the actual uploaded arrays for two touching filled chunks on opposite sides
    /// of x=0. Each triangle must belong to an outer plane of their combined box.
    #[test]
    fn scene_mesh_includes_signed_chunks_and_culls_the_shared_face() {
        use bevy::render::mesh::VertexAttributeValues;
        use voxelis::{MaxDepth, spatial::VoxOpsBulkWrite};

        let mut model = VoxModel::empty(MaxDepth::new(6), 2.0, 8192);
        let store = model.get_interner();
        for pos in [IVec3::NEG_X, IVec3::ZERO] {
            model.get_or_create_chunk(pos).fill(&mut store.write(), 7);
        }
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, AssetPlugin::default()))
            .init_asset::<Image>()
            .init_asset::<Mesh>()
            .init_asset::<StandardMaterial>()
            .insert_resource(ModelResource(model))
            .insert_resource(ModelSettings { lod: Lod::new(0) })
            .add_systems(Startup, setup);
        app.update();
        let world = app.world_mut();
        let mut surfaces = world.query_filtered::<&Mesh3d, With<ModelMesh>>();
        let mesh = world
            .resource::<Assets<Mesh>>()
            .get(&surfaces.single(world).unwrap().0)
            .unwrap();
        let Some(VertexAttributeValues::Float32x3(vertices)) =
            mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            panic!("missing positions")
        };
        let Some(VertexAttributeValues::Float32x3(normals)) =
            mesh.attribute(Mesh::ATTRIBUTE_NORMAL)
        else {
            panic!("missing normals")
        };
        let indices: Vec<_> = mesh.indices().unwrap().iter().collect();
        let min = Vec3::new(-2.0, 0.0, 0.0);
        let max = Vec3::splat(2.0);
        let mut areas = [0.0; 6];
        let (triangles, remainder) = indices.as_chunks::<3>();
        assert!(remainder.is_empty());
        for triangle in triangles {
            let [a, b, c] = triangle.map(|index| Vec3::from(vertices[index]));
            let cross = (b - a).cross(c - a);
            let n = cross.normalize();
            let sides = [
                Vec3::NEG_X,
                Vec3::X,
                Vec3::NEG_Y,
                Vec3::Y,
                Vec3::NEG_Z,
                Vec3::Z,
            ];
            let face = sides.iter().position(|side| *side == n).unwrap();
            let axis = face / 2;
            for &index in triangle {
                let point = Vec3::from(vertices[index]);
                assert_eq!(Vec3::from(normals[index]), n);
                assert!(point.cmpge(min).all() && point.cmple(max).all());
                assert_eq!(
                    point[axis],
                    if face % 2 == 0 { min[axis] } else { max[axis] }
                );
            }
            areas[face] += cross.length() / 2.0;
        }
        assert_eq!(areas, [4.0, 4.0, 8.0, 8.0, 8.0, 8.0]);
    }
}
