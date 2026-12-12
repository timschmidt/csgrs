//! Criterion workloads for retained field queries, preview sampling and contour reports.

use criterion::{Criterion, black_box};
use hyperlattice::{Matrix4, Vector3};
use hyperlimit::{Plane3, Point3};
use hyperreal::Real;
use hypersdf::{
    Sdf, SdfCoordinate, SdfExpr, SdfGradientContourReport, SdfPreviewGrid, SdfProjectionProposal,
    SdfProjectionProposalKind, SdfProjectionReplayStatus, SdfSamplingPrecision, SdfVoxelCellGrid,
};

/// Convert an integer fixture coordinate to an exact scalar.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Construct a point on the integer lattice used by the workloads.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Build fields and sample locations once. Time point queries, preview exports and replay,
/// including the owned input clones required by the grid and proposal entry points.
fn bench_point_classification(c: &mut Criterion) {
    let plane = Sdf::new(SdfExpr::plane(Plane3::new(p(0, 0, 1), r(-5))));
    let slab = Sdf::new(SdfExpr::slab(Plane3::new(p(0, 0, 1), r(0)), r(5)));
    let cylinder = Sdf::new(SdfExpr::cylinder(
        SdfCoordinate::Z,
        p(0, 0, 0),
        r(100),
        r(5),
    ));
    let capsule = Sdf::new(SdfExpr::capsule(SdfCoordinate::Z, p(0, 0, 0), r(100), r(5)));
    let torus = Sdf::new(SdfExpr::torus(SdfCoordinate::Z, p(0, 0, 0), r(25), r(4)));
    let sphere = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(100)));
    let aabb = Sdf::new(SdfExpr::aabb(p(-10, -10, -10), p(10, 10, 10)));
    let rounded_aabb = Sdf::new(SdfExpr::rounded_aabb(
        p(-10, -10, -10),
        p(10, 10, 10),
        r(25),
    ));
    let csg =
        Sdf::new(SdfExpr::sphere(p(-4, 0, 0), r(25)).union(SdfExpr::sphere(p(4, 0, 0), r(25))));
    let translated = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(100)).translate(p(10, 0, 0)));
    let swap_xy = Matrix4([
        [r(0), r(1), r(0), r(0)],
        [r(1), r(0), r(0), r(0)],
        [r(0), r(0), r(1), r(0)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let affine = Sdf::new(
        SdfExpr::x()
            .affine_transform(swap_xy)
            .expect("invertible affine transform"),
    );
    let offset = Sdf::new(SdfExpr::aabb(p(-10, -10, -10), p(10, 10, 10)).offset(r(2)));
    let coordinate = Sdf::new(SdfExpr::x().offset(r(1)));
    let linear = Sdf::new(SdfExpr::linear(Vector3([r(2), r(-3), r(5)]), r(-7)));
    let arithmetic = Sdf::new(
        SdfExpr::x()
            .add_expr(SdfExpr::y())
            .mul_expr(SdfExpr::z().abs()),
    );
    let sqrt_expr = Sdf::new(SdfExpr::x().mul_expr(SdfExpr::x()).sqrt());
    let trig_expr = Sdf::new(SdfExpr::x().sin().add_expr(SdfExpr::y().cos()));
    let point = p(3, 4, 5);

    c.bench_function("hypersdf plane point classification", |b| {
        b.iter(|| plane.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf slab point classification", |b| {
        b.iter(|| slab.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf cylinder point classification", |b| {
        b.iter(|| cylinder.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf capsule point classification", |b| {
        b.iter(|| capsule.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf torus point classification", |b| {
        b.iter(|| torus.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf sphere point classification", |b| {
        b.iter(|| sphere.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf aabb point classification", |b| {
        b.iter(|| aabb.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf rounded aabb point classification", |b| {
        b.iter(|| rounded_aabb.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf csg union point classification", |b| {
        b.iter(|| csg.classify_point(black_box(&point)))
    });

    let points = [
        p(0, 0, 0),
        p(1, 2, 3),
        p(3, 4, 5),
        p(10, 10, 10),
        p(-4, 0, 0),
        p(4, 0, 0),
    ];
    c.bench_function("hypersdf point batch classification", |b| {
        b.iter(|| csg.classify_points(black_box(points.iter())))
    });
    c.bench_function("hypersdf preview sample points f32", |b| {
        b.iter(|| csg.sample_points_preview(black_box(points.iter()), SdfSamplingPrecision::F32))
    });
    let grid = SdfPreviewGrid::new(p(-2, -2, -2), p(1, 1, 1), [4, 4, 4]);
    c.bench_function("hypersdf preview sample grid f32", |b| {
        b.iter(|| csg.sample_grid_preview(black_box(grid.clone()), SdfSamplingPrecision::F32))
    });
    c.bench_function("hypersdf mesh preview diagnostic", |b| {
        b.iter(|| csg.mesh_preview_from_grid(black_box(grid.clone()), SdfSamplingPrecision::F32))
    });
    let dual_affine = Sdf::new(SdfExpr::x());
    let dual_grid = SdfPreviewGrid::new(p(-1, -1, -1), p(2, 2, 2), [2, 2, 2]);
    c.bench_function("hypersdf dual contouring exact affine report", |b| {
        b.iter(|| {
            dual_affine.dual_contouring_report_from_grid(
                black_box(dual_grid.clone()),
                SdfSamplingPrecision::F64,
            )
        })
    });
    let signed_grid_samples = dual_affine
        .sample_grid_preview(dual_grid.clone(), SdfSamplingPrecision::F64)
        .expect("bench signed grid");
    c.bench_function("hypersdf dual contouring signed-grid proposal", |b| {
        b.iter(|| {
            hypersdf::SdfDualContouringReport::from_signed_grid_samples(black_box(
                signed_grid_samples.clone(),
            ))
        })
    });
    let gradient_grid = SdfPreviewGrid::new(p(-2, 0, 0), p(3, 1, 1), [3, 3, 2]);
    c.bench_function("hypersdf gradient contouring projection report", |b| {
        b.iter(|| {
            dual_affine.gradient_contouring_report_from_grid(
                black_box(gradient_grid.clone()),
                SdfSamplingPrecision::F64,
            )
        })
    });
    let gradient_samples = dual_affine
        .sample_grid_preview(gradient_grid.clone(), SdfSamplingPrecision::F64)
        .expect("bench gradient contour samples");
    c.bench_function("hypersdf gradient contouring signed-grid report", |b| {
        b.iter(|| {
            SdfGradientContourReport::from_signed_grid_samples(black_box(gradient_samples.clone()))
        })
    });
    c.bench_function("hypersdf glsl preview export", |b| {
        b.iter(|| csg.export_glsl_preview(black_box("field"), SdfSamplingPrecision::F32))
    });
    for (name, query, candidate, status) in [
        (
            "hypersdf projection replay interior rejection",
            10,
            5,
            SdfProjectionReplayStatus::RejectedByClassification,
        ),
        (
            "hypersdf projection replay certified boundary",
            15,
            10,
            SdfProjectionReplayStatus::BoundaryCertified,
        ),
    ] {
        let proposal = SdfProjectionProposal::new(
            "criterion-fixture",
            SdfProjectionProposalKind::ClosestPoint,
            p(query, 0, 0),
            p(candidate, 0, 0),
        );
        let report = sphere.replay_projection_proposal(proposal.clone());
        assert_eq!(report.status, status);
        assert_eq!(report.displacement_squared, r(25));
        assert!(report.is_self_consistent());
        c.bench_function(name, |b| {
            b.iter(|| sphere.replay_projection_proposal(black_box(proposal.clone())))
        });
    }
    for (name, field, expected) in [
        (
            "hypersdf affine point gradient",
            &affine,
            Vector3([r(0), r(1), r(0)]),
        ),
        (
            "hypersdf native box point gradient",
            &aabb,
            Vector3([r(0), r(0), r(1)]),
        ),
        (
            "hypersdf native rounded box point gradient",
            &rounded_aabb,
            Vector3([r(0), r(0), r(1)]),
        ),
        (
            "hypersdf native cylinder point gradient",
            &cylinder,
            Vector3([r(0), r(0), r(1)]),
        ),
        (
            "hypersdf native capsule point gradient",
            &capsule,
            Vector3([r(6), r(8), r(0)]),
        ),
        (
            "hypersdf torus point gradient",
            &torus,
            Vector3([r(252), r(336), r(1420)]),
        ),
        (
            "hypersdf positive square root gradient",
            &sqrt_expr,
            Vector3([r(1), r(0), r(0)]),
        ),
    ] {
        c.bench_function(name, |b| {
            b.iter(|| {
                let result = field.gradient_point(black_box(&point));
                assert!(result.is_certified());
                assert_eq!(result.gradient.as_ref(), Some(&expected));
                black_box(result)
            })
        });
    }
    c.bench_function("hypersdf translated point classification", |b| {
        b.iter(|| translated.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf affine point classification", |b| {
        b.iter(|| affine.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf offset point classification", |b| {
        b.iter(|| offset.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf coordinate point classification", |b| {
        b.iter(|| coordinate.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf linear vector point classification", |b| {
        b.iter(|| linear.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf arithmetic point classification", |b| {
        b.iter(|| arithmetic.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf arithmetic point gradient", |b| {
        b.iter(|| arithmetic.gradient_point(black_box(&point)))
    });
    c.bench_function("hypersdf arithmetic point normal", |b| {
        b.iter(|| arithmetic.normal_point(black_box(&point)))
    });
    c.bench_function("hypersdf sqrt point classification", |b| {
        b.iter(|| sqrt_expr.classify_point(black_box(&point)))
    });
    c.bench_function("hypersdf trig point classification", |b| {
        b.iter(|| trig_expr.classify_point(black_box(&point)))
    });
}

/// Query closed boxes for classifications, bounds and Lipschitz estimates. The voxel
/// workload includes cloning the grid and materializing the returned cell reports.
fn bench_cell_classification(c: &mut Criterion) {
    let sphere = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(10_000)));
    let slab = Sdf::new(SdfExpr::slab(Plane3::new(p(0, 0, 1), r(0)), r(100)));
    let cylinder = Sdf::new(SdfExpr::cylinder(
        SdfCoordinate::Z,
        p(0, 0, 0),
        r(10_000),
        r(100),
    ));
    let capsule = Sdf::new(SdfExpr::capsule(
        SdfCoordinate::Z,
        p(0, 0, 0),
        r(10_000),
        r(100),
    ));
    let torus = Sdf::new(SdfExpr::torus(
        SdfCoordinate::Z,
        p(0, 0, 0),
        r(10_000),
        r(100),
    ));
    let aabb = Sdf::new(SdfExpr::aabb(p(-100, -100, -100), p(100, 100, 100)));
    let rounded_aabb = Sdf::new(SdfExpr::rounded_aabb(
        p(-100, -100, -100),
        p(100, 100, 100),
        r(400),
    ));
    let swap_xy = Matrix4([
        [r(0), r(1), r(0), r(0)],
        [r(1), r(0), r(0), r(0)],
        [r(0), r(0), r(1), r(0)],
        [r(0), r(0), r(0), r(1)],
    ]);
    let affine = Sdf::new(
        SdfExpr::x()
            .affine_transform(swap_xy)
            .expect("invertible affine transform"),
    );
    let linear = Sdf::new(SdfExpr::linear(Vector3([r(2), r(-3), r(5)]), r(-7)));
    let arithmetic = Sdf::new(
        SdfExpr::x()
            .add_expr(SdfExpr::constant(r(2)))
            .mul_expr(SdfExpr::y().sub_expr(SdfExpr::constant(r(1))))
            .abs(),
    );
    let sqrt_expr = Sdf::new(SdfExpr::x().add_expr(SdfExpr::constant(r(100))).sqrt());
    let min = p(-10, -10, -10);
    let max = p(10, 10, 10);

    c.bench_function("hypersdf sphere cell classification", |b| {
        b.iter(|| sphere.classify_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf aabb cell classification", |b| {
        b.iter(|| aabb.classify_cell(black_box(&min), black_box(&max)))
    });

    let mins = [p(-10, -10, -10), p(90, 90, 90), p(200, 200, 200)];
    let maxs = [p(10, 10, 10), p(110, 110, 110), p(210, 210, 210)];
    c.bench_function("hypersdf cell batch classification", |b| {
        b.iter(|| sphere.classify_cells(black_box(mins.iter().zip(maxs.iter()))))
    });
    let voxel_grid = SdfVoxelCellGrid::new(p(-100, -100, -100), p(50, 50, 50), [4, 4, 4]);
    c.bench_function("hypersdf voxel grid classification", |b| {
        b.iter(|| sphere.classify_voxel_grid(black_box(voxel_grid.clone())))
    });
    c.bench_function("hypersdf sphere cell interval", |b| {
        b.iter(|| sphere.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf sphere cell lipschitz", |b| {
        b.iter(|| sphere.lipschitz_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf slab cell interval", |b| {
        b.iter(|| slab.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf cylinder cell interval", |b| {
        b.iter(|| cylinder.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf capsule cell interval", |b| {
        b.iter(|| capsule.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf torus cell interval", |b| {
        b.iter(|| torus.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf aabb cell interval", |b| {
        b.iter(|| aabb.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf rounded aabb cell interval", |b| {
        b.iter(|| rounded_aabb.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf affine cell interval", |b| {
        b.iter(|| affine.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf linear vector cell interval", |b| {
        b.iter(|| linear.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf arithmetic cell interval", |b| {
        b.iter(|| arithmetic.interval_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf arithmetic cell lipschitz", |b| {
        b.iter(|| arithmetic.lipschitz_cell(black_box(&min), black_box(&max)))
    });
    c.bench_function("hypersdf sqrt cell interval", |b| {
        b.iter(|| sqrt_expr.interval_cell(black_box(&min), black_box(&max)))
    });
}

/// Run both groups with Criterion's command-line workload selection.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_point_classification(&mut criterion);
    bench_cell_classification(&mut criterion);
}

/// Run the selected field queries, then write Criterion's final summary.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
