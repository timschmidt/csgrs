//! Completed repeated curved Booleans with exact checks, materialization and replay.
//! New successful compositions have absolute costs, not speedups against failures.
#[allow(dead_code)]
#[path = "../tests/support/coplanar.rs"]
mod acceptance;
use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

/// Delegate to the system allocator while recording requests in the measured interval.
struct CountingAllocator;
/// Process-wide switch enabled only inside the timed loop.
static COUNTING: AtomicBool = AtomicBool::new(false);
/// Number of allocation, zeroed-allocation and reallocation requests in the interval.
static CALLS: AtomicUsize = AtomicUsize::new(0);
/// Sum of requested allocation sizes, including the full new size of a reallocation.
static BYTES: AtomicUsize = AtomicUsize::new(0);
/// Count a request before forwarding it, whether or not allocation succeeds.
fn record(size: usize) {
    if COUNTING.load(Ordering::Relaxed) {
        CALLS.fetch_add(1, Ordering::Relaxed);
        BYTES.fetch_add(size, Ordering::Relaxed);
    }
}
// SAFETY: The original pointers and layouts pass unchanged to System; the
// independent counters neither inspect allocations nor change their lifetime.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Count the requested layout then allocate through the system allocator.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc(layout) }
    }
    /// Count the layout and delegate zero initialization to the system allocator.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc_zeroed(layout) }
    }
    /// Count the requested new size before resizing the original allocation.
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        record(size);
        unsafe { System.realloc(ptr, layout, size) }
    }
    /// Release the allocation without charging a request or subtracting its size.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}
/// Install the counting wrapper for this benchmark executable.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Use a completed warm-up receipt as the expected value for every timed run. Emit total elapsed time, allocation requests and requested bytes.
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
/// Measure nine untransformed Boolean chains, the 54-case similarity matrix and circular boundary provenance.
fn main() {
    for (kind, family) in [
        (0, "torus_axial"),
        (1, "torus_longitudinal"),
        (2, "cone_longitudinal"),
    ] {
        for (operation, name) in [(0, "recut"), (1, "clear_and_recover"), (2, "reconstruct")] {
            measure(&format!("coplanar/{family}/{name}"), 3, "certified", || {
                acceptance::original(kind, operation)
            });
        }
    }
    measure("coplanar/similarity_matrix", 1, "certified", || {
        let (count, receipt) = acceptance::transforms();
        assert_eq!(count, 54);
        receipt
    });
    measure(
        "coplanar/circular_boundary_provenance",
        3,
        "certified",
        || acceptance::circular_boundary_provenance() as u64,
    );
}
