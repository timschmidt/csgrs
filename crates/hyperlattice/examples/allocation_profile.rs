//! Count allocations for four carrier operations across 22 shared scalar recipes.
//!
//! Fixture construction and one warm-up precede each row. Counts include result
//! destruction and any later cache activity. Traffic includes each successful
//! resize's full new size. Peak and signed net change cover the entire window.
//! The process-wide allocator excludes RSS and storage internal to System.
//! The example checks each scalar's public structural kind. The output reports
//! allocation observations and supplies no independent geometry oracle.

/// Process allocator and signed requested-byte accounting shared by the profiling examples.
#[path = "../../../benchmarks/support/allocation_window.rs"]
mod allocation_window;
use allocation_window::AllocationStats;

/// Positive exact scalar recipes and their expected public structural categories.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod representations;

use hyperlattice::{Complex, Matrix3, Matrix4, Point3, Real, Vector3};

/// Number of measured calls per row when the optional positive count is omitted.
const DEFAULT_ITERATIONS: usize = 128;

/// Count a warmed carrier operation, including destruction of its completed result.
fn measure<T>(iterations: usize, operation: impl FnMut() -> T) -> AllocationStats {
    allocation_window::measure(iterations, operation, |_| {})
}

/// Print per-call event and traffic averages and whole-window live-byte changes.
fn print_row(name: &str, operation: &str, iterations: usize, stats: AllocationStats) {
    let divisor = iterations as f64;
    println!(
        "| {name} | {operation} | {:.2} | {:.2} | {:.1} | {:.2} | {} | {} |",
        stats.allocations as f64 / divisor,
        stats.deallocations as f64 / divisor,
        stats.allocated_bytes as f64 / divisor,
        stats.reallocations as f64 / divisor,
        stats.peak_delta,
        stats.live_delta,
    );
}

/// Parse the first optional positive usize, construct fixtures, and print 88 allocation rows.
///
/// Missing input defaults to 128; invalid parsing or zero panics, and additional
/// arguments are ignored. Type-size output is inline Rust layout size, excluding
/// heap referents. For each recipe, measures complex self-product, a tuple of vector
/// self-dot/self-cross, Matrix3 determinant, and affine Matrix4 point transformation.
/// The tuple is one counted operation, not separate dot/cross rows. Inputs are built
/// outside their windows. The transform must return Ok; no independent exact output,
/// private representation, topology, or certainty assertion qualifies the measurements.
fn main() {
    let iterations = std::env::args()
        .nth(1)
        .map(|value| value.parse().expect("iteration count must be an integer"))
        .unwrap_or(DEFAULT_ITERATIONS);
    assert!(iterations > 0, "iteration count must be positive");

    let values = representations::optimized_certificate_representatives();
    assert_eq!(values.len(), 22, "update the Real allocation corpus");
    println!("Hyperlattice allocation profile ({iterations} iterations per row)\n");
    println!(
        "Type sizes: Real={} Complex={} Vector3={} Matrix3={} Matrix4={} bytes\n",
        size_of::<Real>(),
        size_of::<Complex>(),
        size_of::<Vector3>(),
        size_of::<Matrix3>(),
        size_of::<Matrix4>(),
    );
    println!(
        "| Certificate | Operation | allocs/op | deallocs/op | bytes/op | reallocs/op | peak live delta | end live delta |"
    );
    println!("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |");

    for case in values {
        let name = case.certificate;
        let value = case.value;
        let complex = Complex::new(value.clone(), Real::one());
        print_row(
            name,
            "complex multiply",
            iterations,
            measure(iterations, || &complex * &complex),
        );

        let vector = Vector3::new([value.clone(), Real::one(), Real::from(2)]);
        print_row(
            name,
            "vector dot/cross",
            iterations,
            measure(iterations, || (vector.dot(&vector), vector.cross(&vector))),
        );

        let matrix3 = Matrix3::new([
            [value.clone(), Real::one(), Real::zero()],
            [Real::zero(), Real::from(2), Real::one()],
            [Real::one(), Real::zero(), Real::from(3)],
        ]);
        print_row(
            name,
            "matrix3 determinant",
            iterations,
            measure(iterations, || matrix3.determinant()),
        );

        let matrix4 = Matrix4::affine_translation([value.clone(), Real::from(2), Real::from(3)]);
        let point = Point3::new(value, Real::one(), Real::from(2));
        print_row(
            name,
            "matrix4 point transform",
            iterations,
            measure(iterations, || {
                matrix4
                    .transform_point3(&point)
                    .expect("affine transform remains finite")
            }),
        );
        assert_eq!(
            point.x.detailed_facts().symbolic.kind,
            case.public_kind,
            "{name}"
        );
    }
}
