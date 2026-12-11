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

use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, Ordering};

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

/// Forward requests to the system allocator and record events during one measurement window.
/// Totals fit in 64-bit counters for the supported profiling runs.
struct CountingAllocator {
    /// Sampled by each hook. Windows must be disjoint and workers quiescent at their boundaries.
    enabled: AtomicBool,
    /// Successful fresh allocation calls during the window.
    allocations: AtomicU64,
    /// Free calls during the window, including blocks allocated earlier.
    deallocations: AtomicU64,
    /// Successful resizes, including in-place resizes.
    reallocations: AtomicU64,
    /// Sum of fresh layout sizes and full new sizes of successful resizes.
    allocated_bytes: AtomicU64,
    /// Current requested-byte change since the beginning of this window.
    live_delta: AtomicI64,
    /// Greatest live delta observed, including the initial zero.
    peak_delta: AtomicI64,
}

/// Count requests from the example and all dependencies in the same process.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator::new();

impl CountingAllocator {
    /// Construct a disabled allocator with zero counters.
    const fn new() -> Self {
        Self {
            enabled: AtomicBool::new(false),
            allocations: AtomicU64::new(0),
            deallocations: AtomicU64::new(0),
            reallocations: AtomicU64::new(0),
            allocated_bytes: AtomicU64::new(0),
            live_delta: AtomicI64::new(0),
            peak_delta: AtomicI64::new(0),
        }
    }

    /// Clear the preceding window, then enable process-wide accounting on this allocator.
    fn start(&self) -> CountingGuard<'_> {
        for counter in [
            &self.allocations,
            &self.deallocations,
            &self.reallocations,
            &self.allocated_bytes,
        ] {
            counter.store(0, Ordering::Relaxed);
        }
        self.live_delta.store(0, Ordering::Relaxed);
        self.peak_delta.store(0, Ordering::Relaxed);
        self.enabled.store(true, Ordering::SeqCst);
        CountingGuard(self)
    }

    /// Add a signed event to the balance. Only an increase can raise the observed peak.
    fn record_delta(&self, delta: i64) {
        let before = self.live_delta.fetch_add(delta, Ordering::Relaxed);
        if delta > 0 {
            self.peak_delta
                .fetch_max(before.wrapping_add(delta), Ordering::Relaxed);
        }
    }

    /// Read individual counters after the measured work finishes. Concurrent reads and
    /// writes across different counters do not form a single atomic observation.
    fn snapshot(&self) -> AllocationStats {
        AllocationStats {
            allocations: self.allocations.load(Ordering::Relaxed),
            deallocations: self.deallocations.load(Ordering::Relaxed),
            reallocations: self.reallocations.load(Ordering::Relaxed),
            allocated_bytes: self.allocated_bytes.load(Ordering::Relaxed),
            peak_delta: self.peak_delta.load(Ordering::Relaxed),
            live_delta: self.live_delta.load(Ordering::Relaxed),
        }
    }
}

/// Delegate pointer ownership, alignment and layout requirements to `System`.
/// The hooks update atomics without allocating. The default zeroed allocation
/// method passes through this allocator's fresh-allocation hook.
// SAFETY: pointers and layouts are forwarded unchanged to the same underlying allocator.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Count a fresh layout only if the system allocator supplies the block.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() && self.enabled.load(Ordering::Relaxed) {
            self.allocations.fetch_add(1, Ordering::Relaxed);
            self.allocated_bytes
                .fetch_add(layout.size() as u64, Ordering::Relaxed);
            self.record_delta(layout.size() as i64);
        }
        pointer
    }

    /// Account for the entire released layout even if the allocation predates this row.
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        if self.enabled.load(Ordering::Relaxed) {
            self.deallocations.fetch_add(1, Ordering::Relaxed);
            self.record_delta(-(layout.size() as i64));
        }
        unsafe { System.dealloc(pointer, layout) };
    }

    /// Charge the full new request to traffic and the signed size difference to live bytes.
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let replacement = unsafe { System.realloc(pointer, layout, new_size) };
        if !replacement.is_null() && self.enabled.load(Ordering::Relaxed) {
            self.reallocations.fetch_add(1, Ordering::Relaxed);
            self.allocated_bytes
                .fetch_add(new_size as u64, Ordering::Relaxed);
            self.record_delta(new_size as i64 - layout.size() as i64);
        }
        replacement
    }
}

/// Measurements for a complete row after dropping every returned triangulation.
struct AllocationStats {
    /// Successful fresh allocation count.
    allocations: u64,
    /// Number of released blocks.
    deallocations: u64,
    /// Successful resize count.
    reallocations: u64,
    /// Requested bytes including the full destination size of every successful resize.
    allocated_bytes: u64,
    /// Maximum growth in requested live bytes above the row’s starting balance.
    peak_delta: i64,
    /// Net requested-byte change. Releasing pre-existing storage can give a negative value.
    live_delta: i64,
}

/// End a measurement window on normal return or unwinding.
struct CountingGuard<'a>(
    /// Allocator whose hooks are recording this window.
    &'a CountingAllocator,
);

impl Drop for CountingGuard<'_> {
    /// Stop adding new events while keeping this window’s readings available.
    fn drop(&mut self) {
        self.0.enabled.store(false, Ordering::SeqCst);
    }
}

/// Warm the actual workload once and count allocations across `iterations` calls and drops.
/// Return the allocation snapshot and the number of qualified measured outcomes.
fn measure<T>(
    iterations: usize,
    mut operation: impl FnMut() -> TriangulationOutcome<T>,
) -> (AllocationStats, usize) {
    drop(black_box(operation()));
    let mut terminal_calls = 0;
    let guard = ALLOCATOR.start();
    for _ in 0..iterations {
        let outcome = black_box(operation());
        if outcome.certainty == TriangulationCertainty::Approximate512Consumed {
            terminal_calls += 1;
        }
    }
    drop(guard);
    (ALLOCATOR.snapshot(), terminal_calls)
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

/// Exercise allocator hooks with known block lifetimes and a fresh measurement epoch.
#[test]
fn freeing_an_older_block_offsets_later_allocations_and_resizes() {
    let allocator = CountingAllocator::new();
    let layout = |size| Layout::from_size_align(size, 8).unwrap();
    // SAFETY: each call below uses the layout of its live block and replaces
    // a resized pointer only after the system allocator reports success.
    unsafe {
        let old = allocator.alloc(layout(96));
        assert!(!old.is_null());
        let guard = allocator.start();
        allocator.dealloc(old, layout(96));
        let small = allocator.alloc(layout(64));
        assert!(!small.is_null());
        let below_start = allocator.snapshot();
        let large = allocator.realloc(small, layout(64), 192);
        assert!(!large.is_null());
        let shrunk = allocator.realloc(large, layout(192), 24);
        assert!(!shrunk.is_null());
        allocator.dealloc(shrunk, layout(24));
        let end = allocator.snapshot();
        drop(guard);

        assert_eq!(below_start.live_delta, -32);
        assert_eq!(below_start.peak_delta, 0);
        assert_eq!(end.live_delta, -96);
        assert_eq!(end.peak_delta, 96);
        assert_eq!(end.allocations, 1);
        assert_eq!(end.deallocations, 2);
        assert_eq!(end.reallocations, 2);
        assert_eq!(end.allocated_bytes, 64 + 192 + 24);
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
