//! Measure repeated curved Booleans, face partitioning and reconstruction with exact checks
//! and native replay. A panic aborts the row before reporting its totals.

/// Quarter, band, similarity and annular partition workflows.
#[allow(dead_code)]
#[path = "../tests/support/sectors.rs"]
mod acceptance;
use acceptance::seam;
/// Rotated frustum reconstruction and height-one band continuation.
#[allow(dead_code)]
#[path = "../tests/support/cone_continuation.rs"]
mod cone;
/// Rotated torus reconstruction in both operand orders.
#[allow(dead_code)]
#[path = "../tests/support/rotated_reconstruction.rs"]
mod reconstruction;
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

/// Repeat each original cut and the annular partition three times. Time the 30 transformed
/// cases as one group, then both union orders for each rotated solid and the frustum band.
/// Receipts hash the checked archives.
fn main() {
    for (kind, name) in [
        (0, "torus_axial_quarter"),
        (1, "torus_longitudinal_quarter"),
        (2, "cone_longitudinal_quarter"),
        (3, "torus_longitudinal_band"),
        (4, "cone_longitudinal_band"),
    ] {
        measure(&format!("sectors/{name}"), 3, "certified", || {
            acceptance::original(kind)
        });
    }
    measure("sectors/similarity_matrix", 1, "certified", || {
        let (count, receipt) = acceptance::transforms();
        assert_eq!(count, 30);
        receipt
    });
    measure(
        "sectors/annular_partition",
        3,
        "certified",
        acceptance::annular_partition,
    );
    for swapped in [false, true] {
        measure(
            &format!("sectors/rotated_torus_reconstruction_{swapped}"),
            1,
            "certified",
            || reconstruction::workflow(swapped),
        );
    }
    for swapped in [false, true] {
        measure(
            &format!("sectors/rotated_cone_reconstruction_{swapped}"),
            1,
            "certified",
            || cone::reconstruction(swapped),
        );
    }
    measure("sectors/rotated_cone_band", 1, "certified", cone::band);
}
