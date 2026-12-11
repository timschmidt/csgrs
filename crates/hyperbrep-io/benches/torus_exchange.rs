//! Completed repeated curved Booleans with exact checks, materialization and replay.
//! New successful compositions have absolute costs, not speedups against failures.
/// Shared modeling and exchange assertions executed in the measured operation.
#[allow(dead_code)]
#[path = "../tests/support/torus_exchange.rs"]
mod acceptance;
use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

/// Forward allocations to the system allocator and count requested storage while measurement is
/// active.
struct CountingAllocator;
/// Process-wide switch for counting requests inside the timed loop.
static COUNTING: AtomicBool = AtomicBool::new(false);
/// Number of allocation, zeroed allocation and reallocation requests in the measured window.
static CALLS: AtomicUsize = AtomicUsize::new(0);
/// Sum of requested sizes, including the entire new size of each reallocation.
static BYTES: AtomicUsize = AtomicUsize::new(0);
/// Count a request before forwarding it, including a request the allocator may refuse.
fn record(size: usize) {
    if COUNTING.load(Ordering::Relaxed) {
        CALLS.fetch_add(1, Ordering::Relaxed);
        BYTES.fetch_add(size, Ordering::Relaxed);
    }
}
// SAFETY: The original pointers and layouts pass unchanged to System; the
// independent counters neither inspect allocations nor change their lifetime.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Record the layout size and forward the allocation.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc(layout) }
    }
    /// Record the layout size and request zeroed storage.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc_zeroed(layout) }
    }
    /// Count the new requested size and forward the original pointer and layout.
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        record(size);
        unsafe { System.realloc(ptr, layout, size) }
    }
    /// Release the original allocation. Cumulative request totals survive deallocation.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}
/// Install the counting wrapper for this benchmark process.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Warm the fixture once, then time complete repetitions and check their text receipts. Print
/// cumulative requests and elapsed nanoseconds for the measured iterations.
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
/// Measure frame and unit exchange, complementary-half reconstruction and the rational-height
/// band in separate windows.
fn main() {
    measure(
        "torus_exchange/whole_frames_units",
        1,
        "certified",
        acceptance::whole,
    );
    measure(
        "torus_exchange/halves_reconstruction",
        1,
        "certified",
        acceptance::halves_and_reconstruction,
    );
    measure(
        "torus_exchange/rational_band",
        1,
        "certified",
        acceptance::rational_band,
    );
}
