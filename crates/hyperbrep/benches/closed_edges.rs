//! Absolute costs of new closed-edge operations, including exact checks and
//! complete archive equality inside the measured loop. Input models are reused.
use hyperbrep::{ArchiveLimits, Curve3Kind, Model, RawModel, Real};
/// Analytic expectations and native replay for the full-circle cylinder fixture.
#[path = "../tests/support/closed_cylinder.rs"]
mod fixture;
use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

/// Forward allocation to the system and count requests during a measured interval.
struct CountingAllocator;
/// Enable process-wide allocation accounting for the timed repetitions.
static COUNTING: AtomicBool = AtomicBool::new(false);
/// Number of allocation, zeroed allocation and reallocation requests while counting.
static CALLS: AtomicUsize = AtomicUsize::new(0);
/// Sum of requested sizes, including the full new size of each reallocation.
static BYTES: AtomicUsize = AtomicUsize::new(0);
/// Charge one request of the supplied size if the measurement is active.
fn record(size: usize) {
    if COUNTING.load(Ordering::Relaxed) {
        CALLS.fetch_add(1, Ordering::Relaxed);
        BYTES.fetch_add(size, Ordering::Relaxed);
    }
}
/// Delegate allocation and release to the system allocator with the supplied layouts.
// SAFETY: The original pointers and layouts pass unchanged to System; the
// independent counters neither inspect allocations nor change their lifetime.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Count the requested layout size and forward allocation.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc(layout) }
    }
    /// Count the requested layout size and forward zero-initialized allocation.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc_zeroed(layout) }
    }
    /// Count the requested new size and forward reallocation.
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        record(size);
        unsafe { System.realloc(ptr, layout, size) }
    }
    /// Release the original allocation without changing the request counters.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}
/// Route allocations in this benchmark executable through the counting allocator.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Compute the FNV-1a fingerprint printed alongside the complete archive size.
fn digest(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf29ce484222325, |h, b| {
        (h ^ u64::from(*b)).wrapping_mul(0x100000001b3)
    })
}

/// Check the expected edge count and surviving full-cap circles before timing. Each of the
/// 100 timed results must match the warm-up archive bytes, counts and cylinder expectations.
fn measure(
    name: &str,
    expected_edges: usize,
    expected_closed_circles: usize,
    mut operation: impl FnMut() -> Model,
) {
    let expected_model = operation();
    fixture::check(&fixture::replay(&expected_model));
    let expected = expected_model.to_json().unwrap();
    let counts = expected_model.counts();
    assert_eq!(counts.edges, expected_edges);
    let closed_circles = expected_model
        .edges()
        .filter(|edge| edge.curve().kind() == Curve3Kind::CircleArc && edge.start() == edge.end())
        .count();
    assert_eq!(closed_circles, expected_closed_circles);
    println!(
        "fixture name={name} vertices={} edges={} edge_uses={} faces={} archive_bytes={} archive_fnv1a64={:016x}",
        counts.vertices,
        counts.edges,
        counts.edge_uses,
        counts.faces,
        expected.len(),
        digest(expected.as_bytes())
    );
    let iterations = 100;
    CALLS.store(0, Ordering::Relaxed);
    BYTES.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);
    let started = Instant::now();
    let mut checksum = 0;
    for _ in 0..iterations {
        let model = operation();
        fixture::check(&model);
        assert_eq!(model.counts(), counts);
        let actual = model.to_json().unwrap();
        assert_eq!(actual, expected);
        checksum += black_box(actual.len());
    }
    let elapsed = started.elapsed();
    COUNTING.store(false, Ordering::Relaxed);
    println!(
        "allocation_metadata name={name} calls={} requested_bytes={}",
        CALLS.load(Ordering::Relaxed),
        BYTES.load(Ordering::Relaxed)
    );
    println!(
        "{name} {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
}

/// Time cylinder construction, two archive replays and separate cap and seam splits.
fn main() {
    let model = fixture::build(Real::zero(), 0, false).unwrap();
    let archive = model.to_json().unwrap();
    let shifted = fixture::build(Real::zero(), -2, true)
        .unwrap()
        .to_json()
        .unwrap();
    measure("closed_edges/build:", 3, 2, || {
        fixture::build(Real::zero(), 0, false).unwrap()
    });
    measure("closed_edges/replay:", 3, 2, || {
        RawModel::from_json(black_box(&archive), &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap()
    });
    measure("closed_edges/split_circle:", 4, 1, || {
        model
            .edges()
            .find(|e| e.curve().kind() == Curve3Kind::CircleArc)
            .unwrap()
            .split(Real::pi().into())
            .unwrap()
            .into_model()
    });
    measure("closed_edges/split_seam:", 4, 2, || {
        model
            .edges()
            .find(|e| e.curve().kind() == Curve3Kind::Line)
            .unwrap()
            .split((Real::one() / Real::from(2)).unwrap().into())
            .unwrap()
            .into_model()
    });
    measure("closed_edges/reversed_shifted_replay:", 3, 2, || {
        RawModel::from_json(black_box(&shifted), &ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap()
    });
}
