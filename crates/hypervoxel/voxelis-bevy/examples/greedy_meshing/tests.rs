//! Headless checks for the greedy-meshing panel, its voxel inputs and Bevy assets.

use super::*;
use bevy::{ecs::system::RunSystemOnce, render::view::visibility::calculate_bounds};
use voxelis::spatial::VoxOpsRead;

/// A sparse initial mesh can grow to the chunk's far walls on the same
/// entity. Its local culling bounds must cover all subsequent fixtures.
#[test]
fn preview_bounds_cover_regenerated_shapes() {
    let mut settings = WorldSettings::default();
    settings.general.shape = Shape::SparseFill;
    let scene = MeshComparison::new(&settings);
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, AssetPlugin::default()))
        .init_asset::<Image>()
        .init_asset::<Mesh>()
        .init_asset::<StandardMaterial>()
        .insert_resource(settings)
        .insert_resource(scene)
        .add_systems(Startup, setup_world)
        .add_systems(Update, calculate_bounds);
    app.update();
    let ecs = app.world_mut();
    let mut query = ecs.query::<(&Mesh3d, &Aabb, &Transform)>();
    let views: Vec<_> = query.iter(ecs).collect();
    assert_eq!(views.len(), 2);
    let handles = (
        ecs.resource::<MeshComparison>().naive_mesh.clone(),
        ecs.resource::<MeshComparison>().greedy_mesh.clone(),
    );
    for (handle, origin) in [
        (&handles.0, Vec3::new(-2.0 * CHUNK_SIZE, 0.0, 0.0)),
        (&handles.1, Vec3::ZERO),
    ] {
        let (_, bounds, transform) = views.iter().find(|(mesh, _, _)| &mesh.0 == handle).unwrap();
        assert_eq!(transform.translation, origin);
        assert_eq!(Vec3::from(bounds.min()), Vec3::ZERO);
        assert_eq!(Vec3::from(bounds.max()), Vec3::splat(CHUNK_SIZE));
    }
    ecs.run_system_once(
        |mut scene: ResMut<MeshComparison>,
         mut meshes: ResMut<Assets<Mesh>>,
         mut settings: ResMut<WorldSettings>| {
            settings.general.shape = Shape::Uniform;
            generate_shape(&settings, &mut scene);
            settings.clear_faces.yz_pos = true;
            scene.generate_naive_mesh(&mut meshes, settings.general.lod(), false);
            scene.generate_greedy_mesh(&settings, &mut meshes, settings.general.lod(), false);
        },
    )
    .unwrap();
    let scene = ecs.resource::<MeshComparison>();
    let assets = ecs.resource::<Assets<Mesh>>();
    assert_eq!(scene.naive_mesh, handles.0);
    assert_eq!(scene.greedy_mesh, handles.1);
    for (handle, stats, triangles) in [
        (&handles.0, &scene.naive_stats, 12),
        (&handles.1, &scene.greedy_stats, 10),
    ] {
        let published = assets.get(handle).unwrap();
        assert_eq!(published.triangles().unwrap().count(), triangles);
        assert_eq!(stats.triangles, triangles);
        assert_eq!(stats.vertices, published.count_vertices());
    }
}

/// Paint the real editor and locate its reset control for a pointer-driven test.
fn draw_controls(
    ctx: &egui::Context,
    settings: &mut WorldSettings,
    events: Vec<egui::Event>,
) -> (bool, Option<egui::Pos2>) {
    let mut changed = false;
    let output = ctx.run(
        egui::RawInput {
            events,
            ..default()
        },
        |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                changed |= shape_controls(ui, settings);
            });
        },
    );
    let reset = output.shapes.iter().find_map(|item| match &item.shape {
        egui::Shape::Text(text) if text.galley.job.text == "Reset Params" => {
            Some(text.visual_bounding_rect().center())
        }
        _ => None,
    });
    (changed, reset)
}

/// Fixed fixtures expose no reset. A click on either noise editor restores
/// its own defaults, keeps the other editor’s values, and requests regeneration.
#[test]
fn reset_only_changes_the_selected_noise_fixture() {
    let ctx = egui::Context::default();
    let mut settings = WorldSettings::default();
    for shape in [
        Shape::Uniform,
        Shape::Sphere,
        Shape::Checkerboard,
        Shape::SparseFill,
        Shape::HollowCube,
        Shape::Diagonal,
    ] {
        settings.general.shape = shape;
        assert_eq!(draw_controls(&ctx, &mut settings, vec![]), (false, None));
    }
    for shape in [
        Shape::TerrainSurface,
        Shape::TerrainFull,
        Shape::OpenSimplex3D,
    ] {
        settings.general.shape = shape;
        settings.terrain_params.scale = 40.0;
        settings.noise_params.scale = 90.0;
        settings.noise_params.offset = Vec3::ONE;
        settings.noise_params.threshold = 0.1;
        let (changed, reset) = draw_controls(&ctx, &mut settings, vec![]);
        assert!(!changed);
        let pos = reset.expect("editable fixture needs its reset button");
        for pressed in [true, false] {
            let events = vec![
                egui::Event::PointerMoved(pos),
                egui::Event::PointerButton {
                    pos,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ];
            let (changed, _) = draw_controls(&ctx, &mut settings, events);
            assert_eq!(changed, !pressed);
        }
        if settings.general.shape == Shape::OpenSimplex3D {
            assert_eq!(settings.terrain_params.scale, 40.0);
            assert_eq!(settings.noise_params.scale, 183.0);
            assert_eq!(settings.noise_params.offset, Vec3::ZERO);
            assert_eq!(settings.noise_params.threshold, 0.51);
        } else {
            assert_eq!(settings.terrain_params.scale, 26.0);
            assert_eq!(settings.noise_params.scale, 90.0);
            assert_eq!(settings.noise_params.offset, Vec3::ONE);
            assert_eq!(settings.noise_params.threshold, 0.1);
        }
    }
}

/// Equal meshes, removed faces, an increase and an empty baseline have distinct reports.
#[test]
fn reduction_is_relative_to_naive_triangles() {
    for (reference, result, percent) in [
        (12, 12, Some(0.0)),
        (12, 6, Some(50.0)),
        (12, 0, Some(100.0)),
        (12, 18, Some(-50.0)),
        (0, 0, None),
        (0, 12, None),
    ] {
        assert_eq!(triangle_reduction(reference, result), percent);
    }
}

/// Shrinking a chunk clamps its active LOD. Refining again keeps that
/// offset and generates the fixture on the new full-resolution grid.
#[test]
fn depth_edits_keep_a_valid_display_grid() {
    let mut settings = WorldSettings::default();
    settings.general.shape = Shape::Diagonal;
    settings.general.lod_level = 4;
    let mut scene = MeshComparison::new(&settings);
    for (depth, level, side) in [(5, 4, 2), (2, 2, 1), (4, 2, 4)] {
        settings.general.set_depth(MaxDepth::new(depth));
        scene.replace_chunk(&settings);
        generate_shape(&settings, &mut scene);
        assert_eq!(settings.general.lod().lod(), level);
        assert_eq!(
            scene.lod_status(settings.general.lod()),
            format!("LOD Level: {level} voxels per axis: {side}")
        );
        let last = IVec3::splat((1 << depth) - 1);
        assert_eq!(scene.chunk.get(&scene.interner, last), Some(1));
        assert_eq!(scene.chunk.get(&scene.interner, last - IVec3::Y), None);
    }
}

/// Check every voxel of the fixed patterns after switching fixtures. The
/// normalized noise at the origin is exactly one half for zero offset.
#[test]
fn selected_fixtures_replace_prior_occupancy() {
    let mut settings = WorldSettings::default();
    settings.general.set_depth(MaxDepth::new(2));
    let mut scene = MeshComparison::new(&settings);
    for shape in [
        Shape::Uniform,
        Shape::Sphere,
        Shape::Checkerboard,
        Shape::SparseFill,
        Shape::HollowCube,
        Shape::Diagonal,
    ] {
        settings.general.shape = shape;
        generate_shape(&settings, &mut scene);
        for x in 0..4 {
            for y in 0..4 {
                for z in 0..4 {
                    let p = IVec3::new(x, y, z);
                    let filled = match settings.general.shape {
                        Shape::Uniform => true,
                        Shape::Sphere => (p - IVec3::splat(2)).length_squared() <= 4,
                        Shape::Checkerboard => (x + y + z) % 2 == 0,
                        Shape::SparseFill => p == IVec3::ZERO,
                        Shape::HollowCube => p.min_element() == 0 || p.max_element() == 3,
                        Shape::Diagonal => x == y && y == z,
                        _ => unreachable!(),
                    };
                    assert_eq!(
                        scene.chunk.get(&scene.interner, p),
                        filled.then_some(1),
                        "{:?} at {p}",
                        settings.general.shape
                    );
                }
            }
        }
    }
    settings.general.shape = Shape::OpenSimplex3D;
    for (cutoff, expected) in [(0.5, Some(1)), (0.51, None)] {
        settings.noise_params.threshold = cutoff;
        generate_shape(&settings, &mut scene);
        assert_eq!(scene.chunk.get(&scene.interner, IVec3::ZERO), expected);
    }
}
