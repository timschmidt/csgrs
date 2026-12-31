//! Test/probe-only counter of allocation requests through the installed allocator.
//!
//! Only one measurement can own the process-wide counters. Callers must
//! still exclude unrelated allocations and finish any workers before returning.
//! Counts include attempted allocations and reallocations, even on failure.
//! They exclude requests bypassing this wrapper and do not measure live or
//! peak memory. A counter overflow invalidates the entire measurement.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// Forward allocations to System while optionally recording requests beforehand.
struct Allocator;
#[global_allocator]
/// Allocator installed for each test/probe executable that includes this module.
static ALLOCATOR: Allocator = Allocator;
/// Exclusive ownership from counter reset through the final snapshot.
static ENABLED: AtomicBool = AtomicBool::new(false);
/// Number of allocation and reallocation requests since the last reset.
static COUNT: AtomicUsize = AtomicUsize::new(0);
/// Sum of requested allocation/reallocation sizes, without subtraction on deallocation.
static BYTES: AtomicUsize = AtomicUsize::new(0);
/// Sticky failure flag for this sample. Allocator callbacks must never unwind.
static OVERFLOW: AtomicBool = AtomicBool::new(false);

/// End the recording scope on return or unwind, before unrelated allocations occur.
struct RecordingScope;

impl Drop for RecordingScope {
    /// Stop counting requests without allocating or changing either counter.
    fn drop(&mut self) {
        ENABLED.store(false, Ordering::Release);
    }
}

/// Whether the process-global counter is currently recording allocation requests.
pub(crate) fn is_recording() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

/// Record a request or a synthetic test size while enabled. Detect wrap from
/// the previous values and defer reporting until outside the allocator.
pub(crate) fn record(bytes: usize) {
    if is_recording() {
        let calls = COUNT.fetch_add(1, Ordering::Relaxed);
        let total = BYTES.fetch_add(bytes, Ordering::Relaxed);
        if calls == usize::MAX || total > usize::MAX - bytes {
            OVERFLOW.store(true, Ordering::Relaxed);
        }
    }
}

/// Preserve System's allocation contract while observing requests without allocating.
/// The unsafe operations forward the caller's pointer/layout requirements unchanged.
unsafe impl GlobalAlloc for Allocator {
    /// Count the requested layout size before delegating, including allocation failures.
    ///
    /// # Safety
    /// The caller must satisfy GlobalAlloc's allocation layout requirements.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        record(layout.size());
        unsafe { System.alloc(layout) }
    }
    /// Forward deallocation without decrementing cumulative request counters.
    ///
    /// # Safety
    /// The pointer and layout must satisfy System's live-allocation deallocation contract.
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) }
    }
    /// Count the full requested new size, then forward reallocation, even on failure.
    ///
    /// # Safety
    /// The pointer, old layout and new size must satisfy GlobalAlloc's reallocation rules.
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        record(size);
        unsafe { System.realloc(pointer, layout, size) }
    }
}

/// Return the closure result, allocation-request count and cumulative requested bytes.
///
/// Claim the counters before resetting them and retain ownership until both
/// totals have been read. Drops inside the closure count. The returned value
/// is dropped outside the measurement. Unwinding releases the counters and
/// preserves the original panic. Each new scope starts with a clean sample.
///
/// # Panics
/// A nested or concurrent measurement panics before invoking its callback.
/// If either total exceeds usize::MAX, panic after the callback returns and
/// before publishing any counts.
pub fn measure<T>(operation: impl FnOnce() -> T) -> (T, usize, usize) {
    assert!(
        ENABLED
            .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
            .is_ok(),
        "allocation measurement already active"
    );
    let scope = RecordingScope;
    COUNT.store(0, Ordering::Relaxed);
    BYTES.store(0, Ordering::Relaxed);
    OVERFLOW.store(false, Ordering::Relaxed);
    let output = operation();
    let calls = COUNT.load(Ordering::Relaxed);
    let bytes = BYTES.load(Ordering::Relaxed);
    let overflow = OVERFLOW.load(Ordering::Relaxed);
    drop(scope);
    assert!(!overflow, "allocation measurement overflow");
    (output, calls, bytes)
}
