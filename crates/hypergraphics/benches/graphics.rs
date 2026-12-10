//! Criterion workloads for scene export, triangle queries and approximate camera picking.

use criterion::{BatchSize, Criterion, black_box};
use hypergraphics::{
    Color3, ExactCamera, ExactMesh, ExactVertex, Point3, PredicatePolicy, Primitive, Real,
    ScreenPoint, Viewport, grid_mesh,
};

/// Lift a bounded integer fixture into the exact scene coordinate type.
fn point(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(Real::from(x), Real::from(y), Real::from(z))
}

/// Exercise both CPU export layouts, grid construction, repeated orientation of one
/// triangle, the shared cache of a clone, and collisions between triangle rows 0 and 4.
fn bench_geometry(c: &mut Criterion) {
    let color = Color3::new(0.2, 0.4, 0.8).expect("finite color");
    let vertices = (0..600)
        .map(|index| ExactVertex::new(point(index, index % 17, index % 31), color))
        .collect();
    let mesh = ExactMesh::new(Primitive::Triangles, vertices);

    c.bench_function("hypergraphics export 600 render vertices64", |b| {
        b.iter(|| mesh.to_render_vertices64())
    });
    c.bench_function("hypergraphics export 600 flat xyz rgb f64", |b| {
        b.iter(|| mesh.to_xyz_rgb_f64())
    });
    c.bench_function("hypergraphics exact grid 201 by 201 lines", |b| {
        b.iter(|| grid_mesh(black_box(100), black_box(Real::from(5)), black_box(color)))
    });

    let orientation_mesh = ExactMesh::new(
        Primitive::Triangles,
        vec![
            ExactVertex::new(point(0, 0, 0), color),
            ExactVertex::new(point(1_000_000, 0, 1), color),
            ExactVertex::new(point(0, 1_000_000, 1), color),
        ],
    );
    let query = point(1, 1, 1);
    c.bench_function("hypergraphics triangle orientation immediate", |b| {
        b.iter(|| {
            orientation_mesh.triangle_orientation_against(
                0,
                black_box(&query),
                PredicatePolicy::STRICT,
            )
        })
    });
    c.bench_function("hypergraphics clone after orientation reuse", |b| {
        b.iter_batched(
            || orientation_mesh.clone(),
            |mesh| mesh.triangle_orientation_against(0, black_box(&query), PredicatePolicy::STRICT),
            BatchSize::SmallInput,
        )
    });

    let mut collision_vertices = Vec::new();
    for offset in 0..5 {
        collision_vertices.extend([
            ExactVertex::new(point(offset * 2, 0, 0), color),
            ExactVertex::new(point(offset * 2 + 1, 0, 0), color),
            ExactVertex::new(point(offset * 2, 1, 0), color),
        ]);
    }
    let collision_mesh = ExactMesh::new(Primitive::Triangles, collision_vertices);
    c.bench_function("hypergraphics colliding orientation cache entries", |b| {
        b.iter(|| {
            for triangle_index in [0, 0, 4, 4] {
                let _ = black_box(collision_mesh.triangle_orientation_against(
                    triangle_index,
                    black_box(&query),
                    PredicatePolicy::STRICT,
                ));
            }
        })
    });
}

/// Reuse a projection and viewport to time ground-plane picking at the screen center.
fn bench_camera(c: &mut Criterion) {
    let camera = ExactCamera::default();
    let viewport = Viewport::new(0.0, 0.0, 1920.0, 1080.0).expect("finite viewport");
    let projection = camera
        .projection64(viewport, PredicatePolicy::STRICT)
        .expect("camera projection");
    let screen = ScreenPoint::new(960.0, 540.0).expect("finite screen point");

    c.bench_function("hypergraphics repeated unproject z0", |b| {
        b.iter(|| {
            hypergraphics::camera::unproject_to_z0(
                black_box(&projection),
                black_box(viewport),
                black_box(screen),
            )
        })
    });
}

/// Run the geometry and camera workloads with the requested Criterion filters.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_geometry(&mut criterion);
    bench_camera(&mut criterion);
}

/// Run the registered group and emit Criterion's final summary.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
