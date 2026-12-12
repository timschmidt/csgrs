//! Complete normalized-region construction, exact STEP exchange and continued modeling.
//! Newly admitted complete workflows have absolute cost; failed paths are not speed baselines.
#[path = "../tests/support/region_extrusion.rs"]
mod acceptance;
use hypercurve::OffsetCap;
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

/// Warm up once, then time the full declared workload and require the same receipt on each iteration.
fn measure(name: &str, iterations: u32, mut operation: impl FnMut() -> (usize, usize, u64)) {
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
        "{{\"case\":\"{name}\",\"iterations\":{iterations},\"outcome\":\"certified\",\"step_bytes\":{},\"native_bytes\":{},\"receipt\":{},\"elapsed_ns\":{},\"allocation_calls\":{},\"requested_bytes\":{}}}",
        expected.0,
        expected.1,
        expected.2,
        elapsed.as_nanos(),
        CALLS.load(Ordering::Relaxed),
        BYTES.load(Ordering::Relaxed)
    );
}
/// Measure all four cap/direction combinations including checked Booleans, both serialized outputs and their joint hash.
fn main() {
    for cap in [OffsetCap::Butt, OffsetCap::Round] {
        for reverse in [false, true] {
            measure(
                &format!("region_exchange/{cap:?}/reverse_{reverse}"),
                3,
                || {
                    let (step, native) = acceptance::round_trip(cap, reverse).unwrap();
                    let receipt = step
                        .bytes()
                        .chain(native.bytes())
                        .fold(0xcbf29ce484222325_u64, |hash, byte| {
                            (hash ^ u64::from(byte)).wrapping_mul(0x100000001b3)
                        });
                    (step.len(), native.len(), receipt)
                },
            );
        }
    }
}
