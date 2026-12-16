//! Measure complete cylindrical cuts, including exact checks, native replay and subsequent
//! operations. A panic aborts the row before reporting its totals.

/// Cylinder, bore and annulus fixtures shared with the prism integration tests.
#[allow(dead_code)]
#[path = "../tests/support/prisms.rs"]
mod acceptance;
use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::time::Instant;

/// Forward to the system allocator and count requests during timed sections.
struct CountingAllocator;
/// Gate accounting across all threads for the current measurement.
static COUNTING: AtomicBool = AtomicBool::new(false);
/// Allocation and reallocation attempts since the most recent reset.
static CALLS: AtomicUsize = AtomicUsize::new(0);
/// Sum of requested sizes, independent of deallocation or peak live memory.
static BYTES: AtomicUsize = AtomicUsize::new(0);
/// Add the requested size and one allocation attempt while measurement is enabled.
fn record(size: usize) {
    if COUNTING.load(Ordering::Relaxed) {
        CALLS.fetch_add(1, Ordering::Relaxed);
        BYTES.fetch_add(size, Ordering::Relaxed);
    }
}
// SAFETY: The original pointers and layouts pass unchanged to System; the
// independent counters neither inspect allocations nor change their lifetime.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Count the request before forwarding the unchanged layout to the system allocator.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc(layout) }
    }
    /// Count a zero-filled request and preserve the system allocator’s result.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc_zeroed(layout) }
    }
    /// Count the full requested replacement size, including attempts that fail.
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        record(size);
        unsafe { System.realloc(ptr, layout, size) }
    }
    /// Release through the original allocator without subtracting from cumulative demand.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}
/// Instrument the benchmark process, including its validation dependencies.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Establish a reference receipt outside the timed loop. Count process-wide
/// allocation requests while checking every repetition against that receipt.
/// Emit totals including checks and replay. The caller supplies the outcome label.
/// The wrapping counters measure requested bytes and calls, independent of peak usage.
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

/// Time one repetition after warmup for each of four workflows. The receipts combine archive
/// hashes for each fixture’s checked results.
fn main() {
    measure(
        "prisms/same_height",
        1,
        "certified",
        acceptance::same_height_cylinder,
    );
    measure(
        "prisms/covering_cylinders",
        1,
        "certified",
        acceptance::covering_cylinders,
    );
    measure(
        "prisms/covering_bores",
        1,
        "certified",
        acceptance::covering_bores,
    );
    measure(
        "prisms/annular_cut",
        1,
        "certified",
        acceptance::annular_cut,
    );
}
