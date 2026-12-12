//! One-shot allocation failures confined to the current thread of a test executable.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

/// State of the current thread's one-shot fault injection.
#[derive(Clone, Copy)]
enum Request {
    /// Forward every allocation.
    Idle,
    /// Wait for the selected layout, skipping the specified number of matches.
    Armed {
        /// None matches any layout.
        layout: Option<Layout>,
        /// Number of matching requests still allowed.
        skip: usize,
    },
    /// Preserve the refused layout while subsequent allocations proceed.
    Refused(
        /// Size and alignment requested by the allocator client.
        Layout,
    ),
}

thread_local! {
    /// Only the thread running the selected operation observes an armed request.
    static REQUEST: Cell<Request> = const { Cell::new(Request::Idle) };
}

/// Run an operation with one allocation refusal. A missing layout matches
/// any request. Verify that the injection actually occurred before returning.
pub(crate) fn refuse<T>(layout: Option<Layout>, skip: usize, run: impl FnOnce() -> T) -> T {
    let (result, consumed) = try_refuse(layout, skip, run);
    assert!(consumed.is_some(), "selected allocation never occurred");
    result
}

/// Refuse one matching request if the operation reaches it. Return its actual
/// layout so tests can identify the same allocation inside a public operation.
pub(crate) fn try_refuse<T>(
    layout: Option<Layout>,
    skip: usize,
    run: impl FnOnce() -> T,
) -> (T, Option<Layout>) {
    /// Disarm a pending request if the supplied operation unwinds.
    struct Reset;
    impl Drop for Reset {
        /// Restore the ordinary system allocator for the current thread.
        fn drop(&mut self) {
            REQUEST.set(Request::Idle);
        }
    }
    assert!(matches!(REQUEST.get(), Request::Idle));
    let reset = Reset;
    REQUEST.set(Request::Armed { layout, skip });
    let result = run();
    let consumed = match REQUEST.get() {
        Request::Refused(layout) => Some(layout),
        _ => None,
    };
    drop(reset);
    (result, consumed)
}

/// Consume the armed request before returning null, so error handling can allocate.
fn should_refuse(layout: Layout) -> bool {
    REQUEST
        .try_with(|request| {
            let Request::Armed {
                layout: selected,
                skip,
            } = request.get()
            else {
                return false;
            };
            if selected.is_some_and(|target| target != layout) {
                return false;
            }
            if skip == 0 {
                request.set(Request::Refused(layout));
                true
            } else {
                request.set(Request::Armed {
                    layout: selected,
                    skip: skip - 1,
                });
                false
            }
        })
        .unwrap_or(false)
}

/// Forward successful requests with their original alignment and size.
struct RefusingAllocator;

/// Install the fault injector only in binaries that include this test module.
#[global_allocator]
static ALLOCATOR: RefusingAllocator = RefusingAllocator;

// SAFETY: Each successful request and release uses System with the original
// layout. Refusing a reallocation returns null without releasing the old block.
unsafe impl GlobalAlloc for RefusingAllocator {
    /// Refuse the selected request or allocate through System.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if should_refuse(layout) {
            std::ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }

    /// Preserve the system zero-initialization guarantee on success.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        if should_refuse(layout) {
            std::ptr::null_mut()
        } else {
            unsafe { System.alloc_zeroed(layout) }
        }
    }

    /// Release the original allocation, independently of an armed refusal.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }

    /// Match the requested new layout before forwarding a system resize.
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        // SAFETY: The GlobalAlloc caller supplies a valid new size with this alignment.
        let new_layout = unsafe { Layout::from_size_align_unchecked(size, layout.align()) };
        if should_refuse(new_layout) {
            std::ptr::null_mut()
        } else {
            unsafe { System.realloc(ptr, layout, size) }
        }
    }
}
