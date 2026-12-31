//! Time five completed triangulation calls together for each shared scalar translation.

use criterion::Criterion;

/// Hyperreal's canonical positive scalar recipes and expected structural categories.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod representations;
use representations::fraction;

use hypertri::{
    Constraint, Point2, PointD, PolygonInput, PredicatePolicy, Real, TriangulationContext,
    TriangulationOptions,
};
use std::hint::black_box;
use std::time::Duration;

/// Refresh the stored benchmark catalog for ordinary timing invocations.
#[path = "support/benchmark_report.rs"]
mod benchmark_report;

/// Check the receipt in every measured Hypertri call.
#[path = "../tests/support/certified.rs"]
mod certified;
use certified::certified;

/// Permit terminal decisions across the whole five-operation workload.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Translate the two integer coordinates by their respective scalar offsets.
fn point(tx: &Real, ty: &Real, x: i64, y: i64) -> Point2 {
    Point2::new(tx + Real::from(x), ty + Real::from(y))
}

/// Prepare the translated sites outside the timing loop. One sample iteration creates
/// and drops the Earcut, Delaunay, crossing CDT, 3D Delaunay and runtime polygon outcomes.
/// Each call must succeed with a certified receipt. The timing row combines all five costs.
fn bench_real_representations(c: &mut Criterion) {
    let values = representations::optimized_certificate_representatives();
    assert_eq!(values.len(), 22, "update the Real representation benchmark");

    let mut group = c.benchmark_group("real_representations/full_topology");
    group
        .sample_size(10)
        .warm_up_time(Duration::from_millis(150))
        .measurement_time(Duration::from_millis(500));

    for case in values {
        let name = case.certificate;
        let value = case.value;
        let square = vec![
            point(&value, &value, 0, 0),
            point(&value, &value, 4, 0),
            point(&value, &value, 4, 4),
            point(&value, &value, 0, 4),
        ];
        let crossing = vec![
            point(&value, &value, 0, 0),
            point(&value, &value, 4, 3),
            point(&value, &value, 0, 3),
            point(&value, &value, 4, 0),
        ];
        let constraints = [Constraint::new(0, 1), Constraint::new(2, 3)];
        let nd_points = vec![
            PointD::new(vec![value.clone(), value.clone(), value.clone()]),
            PointD::new(vec![&value + Real::from(2), value.clone(), value.clone()]),
            PointD::new(vec![value.clone(), &value + Real::from(2), value.clone()]),
            PointD::new(vec![value.clone(), value.clone(), &value + Real::from(2)]),
            PointD::new(vec![
                &value + fraction(1, 2),
                &value + fraction(1, 2),
                &value + fraction(1, 2),
            ]),
        ];
        let polygon = PolygonInput::new(square.clone(), Vec::new());

        group.bench_function(name, |b| {
            b.iter(|| {
                black_box(certified(hypertri::earcut(&APPROX, &square, &[]).unwrap()));
                black_box(certified(
                    hypertri::cdt::delaunay(&APPROX, &square).unwrap(),
                ));
                black_box(certified(
                    hypertri::cdt::constrained_delaunay(&APPROX, &crossing, &constraints).unwrap(),
                ));
                black_box(certified(
                    hypertri::nd::delaunay_complex(&APPROX, &nd_points).unwrap(),
                ));
                black_box(certified(
                    hypertri::triangulate_polygon(
                        &APPROX,
                        &polygon,
                        TriangulationOptions::default(),
                    )
                    .unwrap(),
                ));
            })
        });
        assert_eq!(
            value.detailed_facts().symbolic.kind,
            case.public_kind,
            "{name}"
        );
    }
    group.finish();
}

/// Apply Criterion’s CLI configuration, run the scalar workloads and finish the catalog callback.
pub fn benches() {
    let mut criterion = Criterion::default().configure_from_args();
    bench_real_representations(&mut criterion);
    benchmark_report::finish_benchmark_report(&mut criterion);
}

/// Run the registered group and emit Criterion’s final summary using the same CLI options.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
