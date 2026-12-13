//! Completed repeated curved Booleans with exact checks, materialization and replay.
//! New successful compositions have absolute costs, not speedups against failures.
#[allow(dead_code)]
/// Shared STEP acceptance operations, including the independent shape checks.
#[path = "../tests/support/prism_export.rs"]
mod acceptance;
use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

/// Delegate to the system allocator and count allocation requests in the measurement window.
struct CountingAllocator;
/// Process-wide switch for recording requests, including those from other threads.
static COUNTING: AtomicBool = AtomicBool::new(false);
/// Wrapping count of attempted allocations and reallocations while recording.
static CALLS: AtomicUsize = AtomicUsize::new(0);
/// Cumulative requested bytes, charging a reallocation at its full new size.
static BYTES: AtomicUsize = AtomicUsize::new(0);
/// Charge one request before delegation. Counts include failed attempts.
fn record(size: usize) {
    if COUNTING.load(Ordering::Relaxed) {
        CALLS.fetch_add(1, Ordering::Relaxed);
        BYTES.fetch_add(size, Ordering::Relaxed);
    }
}
/// Count requested storage at allocation time and delegate ownership and alignment to System.
// SAFETY: The original pointers and layouts pass unchanged to System; the
// independent counters neither inspect allocations nor change their lifetime.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Count the layout size and allocate through System.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc(layout) }
    }
    /// Count the layout size and request zeroed storage through System.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc_zeroed(layout) }
    }
    /// Charge the new size before forwarding the original pointer and layout.
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        record(size);
        unsafe { System.realloc(ptr, layout, size) }
    }
    /// Release storage through System without changing cumulative request totals.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}
/// Install the counter for allocations made by this executable.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Time each checked operation after one untimed reference run. Emit elapsed time,
/// requested allocation totals and the repeatability receipt for the declared outcome.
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
/// Time completed prism exchange workflows and the nonrational refusal separately.
fn main() {
    measure(
        "prism_exchange/half_cylinder",
        1,
        "certified",
        acceptance::same_height,
    );
    measure(
        "prism_exchange/annular_prism",
        1,
        "certified",
        acceptance::holes,
    );
    measure(
        "prism_exchange/preserved_planar",
        1,
        "certified",
        acceptance::planar_controls,
    );
    measure(
        "prism_exchange/encodable_covering_cuts",
        1,
        "certified",
        acceptance::encodable_covering_cuts,
    );
    measure(
        "prism_exchange/irrational_covering_cut",
        1,
        "unsupported representation",
        acceptance::irrational_covering_cut,
    );
}
