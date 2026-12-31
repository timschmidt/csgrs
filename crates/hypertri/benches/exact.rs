//! Time rational-input planar and higher-dimensional triangulation workloads.

use criterion::{Criterion, black_box};
use hypertri::{Constraint, Point2, PredicatePolicy, Rational, Real, TriangulationContext};

/// Refresh the catalog after ordinary benchmark runs.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;

/// Check the receipt in every measured Hypertri call.
#[path = "../tests/support/certified.rs"]
mod certified;
use certified::certified;

/// Allow terminal decisions on each predicate-bearing workload.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Lift a signed integer to an exact scalar.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Construct an exact fixture ratio. Every call supplies a nonzero denominator.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::from(Rational::fraction(numerator, denominator).unwrap())
}

/// Preserve both scalar coordinates in a planar site.
fn p(x: Real, y: Real) -> Point2 {
    Point2::new(x, y)
}

/// Time Earcut, constraint recovery, Delaunay insertion, structural facts, and
/// N-dimensional construction and validation on fixed inputs. Fixture setup is
/// outside the timing loops. Report rows extract selected fields; their timings
/// include receipt checks, but only the validation rows explicitly test legality.
fn bench_exact_triangulation(c: &mut Criterion) {
    let rational_spike = vec![
        p(r(0), r(0)),
        p(q(1, 1_000_000_000_000), q(1, 1_000_000_000_000_000)),
        p(r(3), r(0)),
        p(r(3), r(2)),
        p(r(0), r(2)),
    ];

    c.bench_function("exact_rational_spike_earcut", |b| {
        b.iter(|| certified(hypertri::earcut(&APPROX, &rational_spike, &[]).unwrap()))
    });
    c.bench_function("exact_rational_spike_earcut_dynamic_policy", |b| {
        b.iter(|| {
            certified(
                hypertri::earcut(black_box(&APPROX), black_box(&rational_spike), &[]).unwrap(),
            )
        })
    });

    let runtime_polygon = hypertri::PolygonInput::new(rational_spike.clone(), Vec::new());
    let runtime_options = hypertri::TriangulationOptions::default();
    c.bench_function("runtime_polygon_triangulation", |b| {
        b.iter(|| {
            certified(
                hypertri::triangulate_polygon(
                    black_box(&APPROX),
                    black_box(&runtime_polygon),
                    black_box(runtime_options),
                )
                .unwrap(),
            )
        })
    });
    c.bench_function("runtime_polygon_triangulation_report", |b| {
        b.iter(|| {
            certified(
                hypertri::triangulate_polygon_with_report(
                    black_box(&APPROX),
                    black_box(&runtime_polygon),
                    black_box(runtime_options),
                )
                .unwrap(),
            )
        })
    });

    c.bench_function("exact_rational_spike_earcut_diagnostics", |b| {
        b.iter(|| {
            let report = certified(hypertri::earcut_report(&APPROX, &rational_spike, &[]).unwrap());
            (
                report.triangles.len(),
                report.diagnostics.ear_tests,
                report.diagnostics.containment_candidates,
                report.diagnostics.containment_prepared_reflex_lookups,
                report.diagnostics.containment_convex_rejects,
                report.diagnostics.prepared_reflex_rebuilds,
                report.diagnostics.prepared_reflex_updates,
                report.diagnostics.containment_bbox_rejects,
                report.diagnostics.containment_tests,
                report.diagnostics.emitted_triangles,
            )
        })
    });

    let mut sawtooth = Vec::new();
    for i in 0..32_i64 {
        sawtooth.push(p(r(i), if i % 2 == 0 { r(0) } else { q(1, 3) }));
    }
    sawtooth.push(p(r(31), r(4)));
    sawtooth.push(p(r(0), r(4)));

    c.bench_function("exact_sawtooth_earcut_candidate_pressure", |b| {
        b.iter(|| {
            // This row intentionally measures the exact ear loop before adding
            // z-order candidate pruning or unsafe indexing. The report counts
            // predicate-stage pressure while topology still routes through
            // exact `hyperlimit` predicates.
            let report = certified(hypertri::earcut_report(&APPROX, &sawtooth, &[]).unwrap());
            (
                report.triangles.len(),
                report.diagnostics.ear_tests,
                report.diagnostics.containment_candidates,
                report.diagnostics.containment_prepared_reflex_lookups,
                report.diagnostics.containment_convex_rejects,
                report.diagnostics.prepared_reflex_rebuilds,
                report.diagnostics.prepared_reflex_updates,
                report.diagnostics.containment_bbox_rejects,
                report.diagnostics.containment_tests,
                report.diagnostics.split_fallbacks,
            )
        })
    });

    let crossing_points = vec![p(r(0), r(0)), p(r(4), r(3)), p(r(0), r(3)), p(r(4), r(0))];
    let crossing_constraints = vec![Constraint::new(0, 1), Constraint::new(2, 3)];

    c.bench_function("exact_cdt_crossing_constraint_split", |b| {
        b.iter(|| {
            certified(
                hypertri::cdt::constrained_delaunay(
                    &APPROX,
                    &crossing_points,
                    &crossing_constraints,
                )
                .unwrap(),
            )
        })
    });

    let separated_cycles = vec![
        p(r(0), r(0)),
        p(r(2), r(0)),
        p(r(2), r(2)),
        p(r(0), r(2)),
        p(r(5), r(0)),
        p(r(7), r(0)),
        p(r(7), r(3)),
        p(r(5), r(3)),
    ];
    let separated_constraints = vec![
        Constraint::new(0, 1),
        Constraint::new(1, 2),
        Constraint::new(2, 3),
        Constraint::new(3, 0),
        Constraint::new(4, 5),
        Constraint::new(5, 6),
        Constraint::new(6, 7),
        Constraint::new(7, 4),
    ];

    c.bench_function("exact_cdt_separated_cycles_general_pslg", |b| {
        b.iter(|| {
            // This is not a polygon-with-holes shortcut. It measures the exact
            // PSLG path that starts from an exact Delaunay triangulation,
            // recovers protected cycle edges, then re-legalizes unprotected
            // edges with exact local Delaunay predicates.
            certified(
                hypertri::cdt::constrained_delaunay(
                    &APPROX,
                    &separated_cycles,
                    &separated_constraints,
                )
                .unwrap(),
            )
        })
    });

    let nonconvex_cavity_points = vec![
        p(r(-2087), r(-1476)),
        p(r(-2676), r(-124)),
        p(r(-1936), r(-2394)),
        p(r(-2561), r(-766)),
        p(r(-1509), r(-832)),
        p(r(-2582), r(-618)),
    ];
    let nonconvex_cavity_constraint = [Constraint::new(1, 2)];
    c.bench_function("exact_cdt_nonconvex_cavity_recovery", |b| {
        b.iter(|| {
            certified(
                hypertri::cdt::constrained_delaunay(
                    &APPROX,
                    &nonconvex_cavity_points,
                    &nonconvex_cavity_constraint,
                )
                .unwrap(),
            )
        })
    });

    let nearly_collinear_hull = vec![
        p(r(-905), r(756)),
        p(r(-1490), r(702)),
        p(r(-1611), r(691)),
        p(r(-2273), r(-576)),
        p(r(-385), r(-1400)),
    ];
    c.bench_function("exact_delaunay_supertriangle_expansion", |b| {
        b.iter(|| certified(hypertri::cdt::delaunay(&APPROX, &nearly_collinear_hull).unwrap()))
    });

    let located_delaunay_points = (0..400_i64)
        .map(|index| {
            p(
                r((index % 20) * 100 + (index * 17) % 31),
                r((index / 20) * 100 + (index * 29) % 37),
            )
        })
        .collect::<Vec<_>>();
    c.bench_function("exact_delaunay_400_located_insertions", |b| {
        b.iter(|| certified(hypertri::cdt::delaunay(&APPROX, &located_delaunay_points).unwrap()))
    });

    let scattered_delaunay_points = (0..400_usize)
        .map(|position| located_delaunay_points[(position * 37) % 400].clone())
        .collect::<Vec<_>>();
    c.bench_function("exact_delaunay_400_scattered_insertions", |b| {
        b.iter(|| certified(hypertri::cdt::delaunay(&APPROX, &scattered_delaunay_points).unwrap()))
    });
    c.bench_function("exact_delaunay_spatial_400_located_input", |b| {
        b.iter(|| {
            certified(hypertri::cdt::delaunay_spatial(&APPROX, &located_delaunay_points).unwrap())
        })
    });
    c.bench_function("exact_delaunay_spatial_400_scattered_input", |b| {
        b.iter(|| {
            certified(hypertri::cdt::delaunay_spatial(&APPROX, &scattered_delaunay_points).unwrap())
        })
    });
    c.bench_function("exact_delaunay_64_located_insertions", |b| {
        b.iter(|| {
            certified(hypertri::cdt::delaunay(&APPROX, &located_delaunay_points[..64]).unwrap())
        })
    });
    c.bench_function("exact_delaunay_spatial_64_located_input", |b| {
        b.iter(|| {
            certified(
                hypertri::cdt::delaunay_spatial(&APPROX, &located_delaunay_points[..64]).unwrap(),
            )
        })
    });

    let shared_denominator_polygon = hypertri::PolygonInput::new(
        vec![
            p(q(0, 3), q(0, 3)),
            p(q(12, 3), q(0, 3)),
            p(q(12, 3), q(9, 3)),
            p(q(0, 3), q(9, 3)),
        ],
        Vec::new(),
    );

    c.bench_function("exact_polygon_input_shared_denominator_facts", |b| {
        b.iter(|| {
            let facts = shared_denominator_polygon.facts();
            (
                facts.all_coordinates_exact_rational(),
                facts.has_shared_denominator_schedule(),
                facts.rings[0].known_axis_aligned_edges,
                facts.rings[0].known_degenerate_edges,
                facts.rings[0].unknown_edge_zero_status,
            )
        })
    });

    let nd_points = vec![
        hypertri::nd::PointD::new(vec![r(0), r(0), r(0), r(0)]),
        hypertri::nd::PointD::new(vec![r(1), r(0), r(0), r(0)]),
        hypertri::nd::PointD::new(vec![r(0), r(1), r(0), r(0)]),
        hypertri::nd::PointD::new(vec![r(0), r(0), r(1), r(0)]),
        hypertri::nd::PointD::new(vec![r(0), r(0), r(0), r(1)]),
        hypertri::nd::PointD::new(vec![q(1, 5), q(1, 5), q(1, 5), q(1, 5)]),
    ];

    c.bench_function("exact_nd_4d_delaunay_complex", |b| {
        b.iter(|| certified(hypertri::nd::delaunay_complex(&APPROX, &nd_points).unwrap()))
    });

    let insertion_base =
        certified(hypertri::nd::delaunay_complex(&APPROX, &nd_points[..5]).unwrap());
    let insertion_point = hypertri::nd::PointD::new(vec![q(1, 5), q(1, 5), q(1, 5), q(1, 5)]);
    c.bench_function("exact_nd_4d_oracle_insertion_report", |b| {
        b.iter(|| {
            let report = certified(
                insertion_base
                    .insert_point_oracle(&APPROX, insertion_point.clone())
                    .unwrap(),
            );
            (
                report.old_cell_count(),
                report.new_cell_count(),
                report.conflict_cells().len(),
                report.boundary_facets().len(),
            )
        })
    });

    let flip_complex = hypertri::DelaunayComplex::from_parts(
        2,
        vec![
            hypertri::PointD::new(vec![r(0), r(0)]),
            hypertri::PointD::new(vec![r(1), r(0)]),
            hypertri::PointD::new(vec![r(1), r(1)]),
            hypertri::PointD::new(vec![r(0), r(1)]),
        ],
        vec![
            hypertri::Simplex::new(vec![0, 1, 2]),
            hypertri::Simplex::new(vec![0, 2, 3]),
        ],
    );
    let flip = hypertri::BistellarFlipD::new(vec![0, 1, 2, 3], vec![1, 3]);
    c.bench_function("exact_nd_bistellar_flip_validate", |b| {
        b.iter(|| {
            let report = certified(flip_complex.validate_bistellar_flip(&APPROX, &flip));
            assert!(report.is_valid(), "{report:?}");
            (
                report.is_valid(),
                report.p(),
                report.q(),
                report.removed_cells().len(),
                report.inserted_cells().len(),
                report.blocks_delaunay(),
            )
        })
    });
    c.bench_function("exact_nd_bistellar_flip_oracle_apply", |b| {
        b.iter(|| {
            let report = certified(flip_complex.flip_oracle(&APPROX, &flip).unwrap());
            (
                report.validation().p(),
                report.validation().q(),
                report.result().cells().len(),
            )
        })
    });

    let mut tds = hypertri::TriangulationDataStructureD::new(3).unwrap();
    let v0 = tds
        .add_finite_vertex(hypertri::PointD::new(vec![r(0), r(0), r(0)]))
        .unwrap();
    let v1 = tds
        .add_finite_vertex(hypertri::PointD::new(vec![r(1), r(0), r(0)]))
        .unwrap();
    let v2 = tds
        .add_finite_vertex(hypertri::PointD::new(vec![r(0), r(1), r(0)]))
        .unwrap();
    let v3 = tds
        .add_finite_vertex(hypertri::PointD::new(vec![r(0), r(0), r(1)]))
        .unwrap();
    tds.add_cell(hypertri::Cell::new(
        vec![v0, v1, v2, v3],
        vec![None, None, None, None],
    ))
    .unwrap();

    c.bench_function("exact_nd_tds_combinatorial_validate", |b| {
        b.iter(|| tds.validate_combinatorial().unwrap())
    });

    c.bench_function("exact_nd_tds_combinatorial_report", |b| {
        b.iter(|| {
            let report = tds.validate_combinatorial_report();
            assert!(report.is_valid(), "{report:?}");
            (
                report.is_valid(),
                report.facet_count(),
                report.boundary_facet_count(),
                report.interior_facet_count(),
                report.violations().len(),
            )
        })
    });

    c.bench_function("exact_nd_tds_manifold_report", |b| {
        b.iter(|| {
            let report = tds.validate_manifold_report(hypertri::TdsBoundaryPolicyD::AllowBoundary);
            assert!(report.is_valid(), "{report:?}");
            (
                report.is_valid(),
                report.finite_facet_count(),
                report.boundary_facet_count(),
                report.interior_facet_count(),
                report.violations().len(),
            )
        })
    });

    c.bench_function("exact_nd_tds_geometric_report", |b| {
        b.iter(|| {
            let report = certified(tds.validate_geometric_report(&APPROX));
            assert!(report.is_valid(), "{report:?}");
            (
                report.is_valid(),
                report.finite_cell_count(),
                report.positive_orientation_count(),
                report.negative_orientation_count(),
                report.cospherical_boundary_count(),
                report.violations().len(),
            )
        })
    });
}

/// Run the workloads with Criterion’s CLI settings, then update the benchmark catalog.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_exact_triangulation(&mut criterion);
    benchmark_report::finish_benchmark_report(&mut criterion);
}

/// Run the benchmark group and emit the final Criterion summary.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
