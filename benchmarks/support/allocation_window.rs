//! Process-wide accounting for warmed allocation-profile examples.
//!
//! Each row starts at zero. Freeing or shrinking a block allocated before the
//! row reduces its signed balance. The peak includes the initial zero. These
//! requested sizes exclude allocator metadata and temporary storage inside
//! System resizes. Workers must be quiescent when starting and ending a row.

use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, Ordering};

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

/// Requested layout traffic and live-byte changes for one observation window.
pub(crate) struct AllocationStats {
    /// Successful fresh allocation count.
    pub(crate) allocations: u64,
    /// Number of released blocks.
    pub(crate) deallocations: u64,
    /// Successful resize count.
    pub(crate) reallocations: u64,
    /// Requested bytes including the full destination size of every successful resize.
    pub(crate) allocated_bytes: u64,
    /// Maximum growth in requested live bytes above the row’s starting balance.
    pub(crate) peak_delta: i64,
    /// Net requested-byte change. Releasing pre-existing storage can give a negative value.
    pub(crate) live_delta: i64,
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

/// Warm once, then count construction, observation and destruction of each measured result.
/// The observer sees only measured values. Allocations it performs are charged to the row.
/// Unwinding disables the counters. Simultaneous or nested measurements share a single
/// process allocator and are unsupported. A zero iteration count still runs the warm-up.
pub(crate) fn measure<T>(
    iterations: usize,
    mut operation: impl FnMut() -> T,
    mut observe: impl FnMut(&T),
) -> AllocationStats {
    drop(black_box(operation()));
    let guard = ALLOCATOR.start();
    for _ in 0..iterations {
        let result = black_box(operation());
        observe(&result);
    }
    drop(guard);
    ALLOCATOR.snapshot()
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
