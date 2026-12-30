//! Heap accounting for resource atlases.
//!
//! An atlas binary installs [`CountingAllocator`] as its global allocator:
//!
//! ```no_run
//! #[global_allocator]
//! static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;
//! ```
//!
//! Successful allocation events and frees check a relaxed flag after delegating
//! to the system allocator. Activation lasts for the rest of the process.
//! Readings include other threads and use requested layout sizes. Allocator
//! metadata, mapped stacks and resident memory have separate accounting.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, Ordering::Relaxed};

/// Forward allocations to the system and measure successful requests
/// process-wide once a resource atlas activates counting. Overlapping
/// measurements share one peak and can include unrelated thread activity.
pub struct CountingAllocator;

/// Enable updates across all threads once a resource atlas starts.
static ACTIVE: AtomicBool = AtomicBool::new(false);
/// Count successful fresh allocation requests observed since activation.
static ALLOCATIONS: AtomicU64 = AtomicU64::new(0);
/// Count successful resize requests, including in-place resizes.
static REALLOCATIONS: AtomicU64 = AtomicU64::new(0);
/// Accumulate fresh request sizes and positive resize increments.
static ALLOCATED: AtomicU64 = AtomicU64::new(0);
/// Net requested bytes since activation. Freeing older blocks can make this negative.
static LIVE: AtomicI64 = AtomicI64::new(0);
/// Highest observed live balance since the most recent window reset.
static PEAK: AtomicI64 = AtomicI64::new(0);

/// Add a successful allocation or resize increment and update the shared peak.
fn grow(bytes: u64) {
    let bytes = bytes as i64;
    let live = LIVE.fetch_add(bytes, Relaxed) + bytes;
    PEAK.fetch_max(live, Relaxed);
}
/// Deduct a free or resize decrement from the signed process balance.
fn shrink(bytes: u64) {
    LIVE.fetch_sub(bytes as i64, Relaxed);
}

/// Forward requests to the system allocator and count successful changes in requested size.
// SAFETY: every call delegates to `System` with the caller's arguments, so
// the layout and pointer contract is System's. The counters touch no memory
// handed out by the allocator.
unsafe impl GlobalAlloc for CountingAllocator {
    /// Record a fresh request when the system allocator returns a block.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc(layout) };
        if !pointer.is_null() && ACTIVE.load(Relaxed) {
            ALLOCATIONS.fetch_add(1, Relaxed);
            ALLOCATED.fetch_add(layout.size() as u64, Relaxed);
            grow(layout.size() as u64);
        }
        pointer
    }
    /// Count a zero-filled block using its requested layout size.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let pointer = unsafe { System.alloc_zeroed(layout) };
        if !pointer.is_null() && ACTIVE.load(Relaxed) {
            ALLOCATIONS.fetch_add(1, Relaxed);
            ALLOCATED.fetch_add(layout.size() as u64, Relaxed);
            grow(layout.size() as u64);
        }
        pointer
    }
    /// Count a successful resize and charge the difference between requested sizes.
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        let moved = unsafe { System.realloc(pointer, layout, size) };
        if !moved.is_null() && ACTIVE.load(Relaxed) {
            REALLOCATIONS.fetch_add(1, Relaxed);
            let (old, new) = (layout.size() as u64, size as u64);
            if new > old {
                ALLOCATED.fetch_add(new - old, Relaxed);
                grow(new - old);
            } else {
                shrink(old - new);
            }
        }
        moved
    }
    /// Release the block, then deduct its requested size if counting is active.
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) };
        if ACTIVE.load(Relaxed) {
            shrink(layout.size() as u64);
        }
    }
}

/// Enable counting and check whether the fresh-allocation counter advances across a probe allocation.
///
/// Blocks freed after activation but allocated before it are subtracted from
/// the live total, so live figures are only meaningful as differences, which
/// is how every measurement uses them.
pub fn activate() -> bool {
    ACTIVE.store(true, Relaxed);
    let before = ALLOCATIONS.load(Relaxed);
    drop(std::hint::black_box(Box::new(0u64)));
    ALLOCATIONS.load(Relaxed) > before
}

/// Counter readings at the start of a measured call.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Mark {
    /// Fresh request count at entry.
    allocations: u64,
    /// Successful resize count at entry.
    reallocations: u64,
    /// Cumulative requested bytes at entry.
    allocated: u64,
    /// Signed process balance immediately before resetting the window peak.
    live: i64,
}

/// Requested heap usage relative to the start of one call. The default
/// snapshot has five zero counters. Cloning copies the observations.
/// Equality compares all five fields, including both request counts.
/// Reading the counters separately does not give an atomic snapshot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Heap {
    /// New allocations (excluding reallocations).
    pub allocations: u64,
    /// Reallocations that succeeded.
    pub reallocations: u64,
    /// Bytes requested by allocations and by reallocation growth.
    pub allocated: u64,
    /// Highest live bytes above the starting live total.
    pub peak: u64,
    /// Live bytes above the start while the result is still held.
    /// A net decrease reports zero here. Residue accounting separately
    /// retains the signed change through destruction of the result.
    pub retained: u64,
}

/// Begin a process-wide window by resetting the peak to the current live balance.
/// Concurrent windows share this peak. Separate atomic reads can observe other threads.
pub(crate) fn mark() -> Mark {
    let live = LIVE.load(Relaxed);
    PEAK.store(live, Relaxed);
    Mark {
        allocations: ALLOCATIONS.load(Relaxed),
        reallocations: REALLOCATIONS.load(Relaxed),
        allocated: ALLOCATED.load(Relaxed),
        live,
    }
}

/// Read the heap metrics while the result is alive and retain the signed live change.
/// A callback can release storage that its input owned before measurement.
pub(crate) fn since(start: Mark) -> (Heap, i128) {
    let live = LIVE.load(Relaxed);
    let heap = Heap {
        allocations: ALLOCATIONS.load(Relaxed).wrapping_sub(start.allocations),
        reallocations: REALLOCATIONS
            .load(Relaxed)
            .wrapping_sub(start.reallocations),
        allocated: ALLOCATED.load(Relaxed).wrapping_sub(start.allocated),
        peak: PEAK.load(Relaxed).max(start.live).abs_diff(start.live),
        retained: live.max(start.live).abs_diff(start.live),
    };
    (heap, i128::from(live) - i128::from(start.live))
}

/// Combine the signed changes during the call and destruction of its result.
/// The caller still holds the input. Sampling around destruction excludes the
/// intervening counter reads, status checks, and diagnostic and shape callbacks.
/// Other threads active in either window contribute to the process totals.
pub(crate) fn residue<R>(call_change: i128, result: R) -> u64 {
    let before_drop = LIVE.load(Relaxed);
    drop(result);
    let drop_change = i128::from(LIVE.load(Relaxed)) - i128::from(before_drop);
    (call_change + drop_change).clamp(0, i128::from(u64::MAX)) as u64
}
