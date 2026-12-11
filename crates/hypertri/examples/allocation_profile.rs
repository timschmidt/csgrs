//! Measure requested heap bytes for five triangulation workloads on 22 scalar recipes.
//!
//! One warm-up and fixture construction precede each row. The window includes
//! result construction and destruction and any cache activity during measured
//! calls. Every row uses the terminal-permitting policy and unwraps each
//! operation. Each row counts the measured calls that consumed an approximate terminal.
//!
//! Live figures are signed changes from the start of the window. A free or
//! shrink of an older block counts in full. Other threads contribute if they
//! allocate during the window. Requested layouts exclude allocator metadata,
//! transient storage inside a resize, resident pages, and stack space.

/// Process allocator and signed requested-byte accounting shared by the profiling examples.
#[path = "../../../benchmarks/support/allocation_window.rs"]
mod allocation_window;
use allocation_window::AllocationStats;

/// Hyperreal's canonical positive scalar recipes and expected structural categories.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod representations;
use representations::fraction;

use hypertri::{
    Constraint, Point2, PointD, PolygonInput, PredicatePolicy, Real, TriangulationCertainty,
    TriangulationContext, TriangulationOptions, TriangulationOutcome,
};

/// Number of measured calls per workload when no iteration count is supplied.
const DEFAULT_ITERATIONS: usize = 64;
/// Permit approximate terminal decisions during triangulation.
const APPROX: TriangulationContext = TriangulationContext::new(PredicatePolicy::APPROXIMATE_512);

/// Warm the actual workload once and count allocations across `iterations` calls and drops.
/// Return the allocation snapshot and the number of qualified measured outcomes.
fn measure<T>(
    iterations: usize,
    operation: impl FnMut() -> TriangulationOutcome<T>,
) -> (AllocationStats, usize) {
    let mut terminal_calls = 0;
    let stats = allocation_window::measure(iterations, operation, |outcome| {
        if outcome.certainty == TriangulationCertainty::Approximate512Consumed {
            terminal_calls += 1;
        }
    });
    (stats, terminal_calls)
}

/// Print per-call event and traffic averages beside the whole-window peak and end deltas.
fn print_row(
    name: &str,
    operation: &str,
    iterations: usize,
    (stats, terminal_calls): (AllocationStats, usize),
) {
    let divisor = iterations as f64;
    println!(
        "| {name} | {operation} | {:.2} | {:.2} | {:.1} | {:.2} | {} | {} | {terminal_calls} |",
        stats.allocations as f64 / divisor,
        stats.deallocations as f64 / divisor,
        stats.allocated_bytes as f64 / divisor,
        stats.reallocations as f64 / divisor,
        stats.peak_delta,
        stats.live_delta,
    );
}

/// Translate an integer site by the same scalar on both axes.
fn point(value: &Real, x: i64, y: i64) -> Point2 {
    Point2::new(value + Real::from(x), value + Real::from(y))
}

/// Profile square, crossing-constraint, tetrahedral and runtime workloads for each recipe.
fn main() {
    let iterations = std::env::args()
        .nth(1)
        .map(|value| value.parse().expect("iteration count must be an integer"))
        .unwrap_or(DEFAULT_ITERATIONS);
    assert!(iterations > 0, "iteration count must be positive");

    let values = representations::optimized_certificate_representatives();
    assert_eq!(values.len(), 22, "update the Real allocation corpus");
    println!("Hypertri allocation profile ({iterations} iterations per row)\n");
    println!(
        "Type sizes: Real={} Point2={} DelaunayTriangulation={} ConstrainedTriangulation={} bytes\n",
        size_of::<Real>(),
        size_of::<Point2>(),
        size_of::<hypertri::cdt::DelaunayTriangulation>(),
        size_of::<hypertri::cdt::ConstrainedTriangulation>(),
    );
    println!(
        "| Certificate | Operation | allocs/op | deallocs/op | bytes/op | reallocs/op | peak live delta | end live delta | terminal calls |"
    );
    println!("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");

    for case in values {
        let name = case.certificate;
        let value = case.value;
        let square = vec![
            point(&value, 0, 0),
            point(&value, 4, 0),
            point(&value, 4, 4),
            point(&value, 0, 4),
        ];
        print_row(
            name,
            "earcut square",
            iterations,
            measure(iterations, || {
                hypertri::earcut(&APPROX, &square, &[]).unwrap()
            }),
        );
        print_row(
            name,
            "Delaunay square",
            iterations,
            measure(iterations, || {
                hypertri::cdt::delaunay(&APPROX, &square).unwrap()
            }),
        );

        let crossing = vec![
            point(&value, 0, 0),
            point(&value, 4, 3),
            point(&value, 0, 3),
            point(&value, 4, 0),
        ];
        let constraints = [Constraint::new(0, 1), Constraint::new(2, 3)];
        print_row(
            name,
            "crossing CDT",
            iterations,
            measure(iterations, || {
                hypertri::cdt::constrained_delaunay(&APPROX, &crossing, &constraints).unwrap()
            }),
        );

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
        print_row(
            name,
            "N-D Delaunay",
            iterations,
            measure(iterations, || {
                hypertri::nd::delaunay_complex(&APPROX, &nd_points).unwrap()
            }),
        );

        let polygon = PolygonInput::new(square.clone(), Vec::new());
        print_row(
            name,
            "runtime polygon",
            iterations,
            measure(iterations, || {
                hypertri::triangulate_polygon(&APPROX, &polygon, TriangulationOptions::default())
                    .unwrap()
            }),
        );
        assert_eq!(
            value.detailed_facts().symbolic.kind,
            case.public_kind,
            "{name}"
        );
    }
}

/// Count only the qualified measured result, excluding a qualified warm-up and later exact results.
#[test]
fn terminal_calls_exclude_warm_up_and_count_each_measured_receipt() {
    use TriangulationCertainty::{Approximate512Consumed, Certified};
    let mut receipts = [
        Approximate512Consumed,
        Certified,
        Approximate512Consumed,
        Certified,
    ]
    .into_iter();
    let (_, terminal_calls) = measure(3, || TriangulationOutcome {
        value: (),
        certainty: receipts.next().unwrap(),
    });
    assert_eq!(terminal_calls, 1);
    assert_eq!(receipts.next(), None);
}
