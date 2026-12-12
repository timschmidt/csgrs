//! New supplied-pcurve workload costs; all output is materialized and checked.
#[allow(dead_code)]
#[path = "../tests/support/analytic_cylinder.rs"]
mod cylinder;
#[path = "../tests/support/supplied_pcurves.rs"]
mod fixture;
use hyperbrep::{BuildError, Real};
use hyperbrep_io::step::{ErrorKind, ImportLimits, StepFile};
use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

/// Forward allocations to the system allocator while optionally counting requests for one complete workload.
struct CountingAllocator;
/// Enables counting only during the measured iterations.
static COUNTING: AtomicBool = AtomicBool::new(false);
/// Number of allocation, zeroed allocation and reallocation requests in the measurement window.
static CALLS: AtomicUsize = AtomicUsize::new(0);
/// Cumulative requested bytes, including the full new size of each reallocation.
static BYTES: AtomicUsize = AtomicUsize::new(0);
/// Add the requested size and one call when the process-wide counter is enabled.
fn record(size: usize) {
    if COUNTING.load(Ordering::Relaxed) {
        CALLS.fetch_add(1, Ordering::Relaxed);
        BYTES.fetch_add(size, Ordering::Relaxed);
    }
}
// SAFETY: The original pointers and layouts pass unchanged to System; the
// independent counters neither inspect allocations nor change their lifetime.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Count the requested layout and forward the allocation to the system.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc(layout) }
    }
    /// Count the requested layout and obtain zeroed storage from the system.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc_zeroed(layout) }
    }
    /// Count the new size and forward the original block and layout to the system.
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        record(size);
        unsafe { System.realloc(ptr, layout, size) }
    }
    /// Free the original system allocation without adding a new allocation request.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}
/// Installs the forwarding allocator for this benchmark executable.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Establish the receipt before timing and require every measured iteration to reproduce it while counting allocation requests.
fn measure(name: &str, iterations: u32, outcome: &str, mut operation: impl FnMut() -> u64) {
    let expected = operation();
    CALLS.store(0, Ordering::Relaxed);
    BYTES.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);
    let started = Instant::now();
    for _ in 0..iterations {
        assert_eq!(black_box(operation()), expected);
    }
    let elapsed = started.elapsed();
    COUNTING.store(false, Ordering::Relaxed);
    println!(
        "{{\"case\":\"{name}\",\"iterations\":{iterations},\"outcome\":\"{outcome}\",\"receipt\":{expected},\"elapsed_ns\":{},\"allocation_calls\":{},\"requested_bytes\":{}}}",
        elapsed.as_nanos(),
        CALLS.load(Ordering::Relaxed),
        BYTES.load(Ordering::Relaxed)
    );
}
/// Import the selected cylinder, check its volume, provenance counts and edge uses, then hash the complete native archive.
fn completed(file: &StepFile<'_>) -> u64 {
    let imported = file
        .import_representation(10, &ImportLimits::default(), &cylinder::context())
        .result
        .unwrap()
        .unwrap();
    assert_eq!(imported.bodies().len(), 1);
    assert_eq!(
        imported.interpreted_entities().len() + imported.retained_entities().len(),
        file.syntax().entities().len()
    );
    let body = &imported.bodies()[0];
    cylinder::equal(
        &body.solid().volume().unwrap(),
        &(Real::from(175) * Real::pi()),
    );
    for edge in body.explicit_edges() {
        let maps = match edge.geometry {
            200 | 230 => 4,
            260 => 3,
            _ => 1,
        };
        assert_eq!(edge.parameters.len(), maps);
        assert!(edge.parameters.iter().any(|map| map.curve == edge.master));
        assert_eq!(edge.edge.uses().count(), 2);
    }
    body.model()
        .to_json()
        .unwrap()
        .as_bytes()
        .iter()
        .fold(0xcbf29ce484222325, |hash, byte| {
            (hash ^ u64::from(*byte)).wrapping_mul(0x100000001b3)
        })
}
/// Verify the supplied curves before timing whole and partitioned imports, native continuation and a displaced nonmaster pcurve refusal.
fn main() {
    fixture::source_maps();
    fixture::representations();
    fixture::composition();
    fixture::failures();
    fixture::admission();
    let full = include_str!("../tests/fixtures/supplied-cylinder.step");
    let partial = fixture::supplied(&cylinder::partitioned());
    for (fresh, reused, source) in [
        ("pcurves/full_fresh", "pcurves/full_reused", full),
        (
            "pcurves/partial_fresh",
            "pcurves/partial_reused",
            partial.as_str(),
        ),
    ] {
        measure(fresh, 100, "certified", || {
            completed(&cylinder::read(source))
        });
        let file = cylinder::read(source);
        measure(reused, 100, "certified", || completed(&file));
    }
    measure("pcurves/edit_replay_composition", 20, "certified", || {
        fixture::composition();
        1
    });
    let bad = cylinder::argument(full, 204, 1, "(2.,7.000000000001)");
    measure(
        "pcurves/reject_nonmaster_height",
        100,
        "invalid input",
        || {
            assert!(matches!(
                cylinder::import(&bad).unwrap_err().kind,
                ErrorKind::Build(BuildError::EdgeUseSupportMismatch)
            ));
            1
        },
    );
}
