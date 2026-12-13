//! Complete axial-tool difference, exact STEP exchange and continued modeling.
//! Newly admitted complete workflows have absolute cost; failed paths are not speed baselines.
/// Run the same strict exchange and modeled-solid checks as the integration tests.
#[path = "../tests/support/axial_cuts.rs"]
mod acceptance;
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

/// Warm up once, then time repeated validated exchanges and require the same byte
/// lengths and hash as the warm-up. Emit elapsed time and cumulative allocation requests.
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
/// Measure three exchanges per contact/gap and orientation combination. Hash STEP
/// and native bytes in order with FNV-1a to check repeatability within each case.
fn main() {
    for disjoint in [false, true] {
        for reflected in [false, true] {
            measure(
                &format!("axial_exchange/disjoint_{disjoint}/reflected_{reflected}"),
                3,
                || {
                    let (step, native) = acceptance::round_trip(disjoint, reflected).unwrap();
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
