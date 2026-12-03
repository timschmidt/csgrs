//! Exercise actual allocation refusals in the two fallible copies used by tuple signs.

/// Selected √2 and a deferring one-root authority with a hook at the fallback boundary.
#[path = "support/represented_roots.rs"]
mod support;

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use hyperreal::{Real, RealSign};
use hypersolve::classification::{Classification, UncertaintyReason};
use hypersolve::{dense_polynomial_tuple_sign, dense_polynomial_tuple_sign_owned};
use support::{Context, ints, on_axis, sqrt2};

thread_local! {
    /// Size and ordinal of the checked reservation to refuse on this test thread.
    static REFUSAL: Cell<Option<(usize, usize)>> = const { Cell::new(None) };
}

/// Delegate ordinary allocations to the system. Refuse the selected tensor buffer once.
struct TensorAllocator;

/// The injection is private to this integration test binary and thread.
#[global_allocator]
static ALLOCATOR: TensorAllocator = TensorAllocator;

// SAFETY: Successful requests and all deallocations use System with their original layout.
// The injected failure returns null before allocating, as permitted by GlobalAlloc.
unsafe impl GlobalAlloc for TensorAllocator {
    /// Count down to the requested allocation and verify its expected layout size.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let refuse = REFUSAL
            .try_with(|slot| match slot.get() {
                Some((size, 0)) => {
                    slot.set(None);
                    layout.size() == size
                }
                Some((size, remaining)) => {
                    slot.set(Some((size, remaining - 1)));
                    false
                }
                None => false,
            })
            .unwrap_or(false);
        if refuse {
            std::ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }

    /// Return a successful system allocation to the same allocator.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

/// Refuse each checked buffer of the borrowed tensor copy before reaching a root authority.
#[test]
fn borrowed_sign_reports_unavailable_storage_and_retries() {
    let sources = [sqrt2()];
    let tensor = on_axis(1, 0, ints(&[0, 1]));
    let coefficients = 2 * size_of::<Real>();
    let context = Context::strict();
    for (size, skip) in [(size_of::<usize>(), 0), (coefficients, 1)] {
        REFUSAL.set(Some((size, skip)));
        let sign = dense_polynomial_tuple_sign(&tensor, &sources, &context).unwrap();
        assert_eq!(
            sign,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(context.authority_calls.get(), 0);
    }
    assert_eq!(
        dense_polynomial_tuple_sign(&tensor, &sources, &context).unwrap(),
        Classification::Decided(RealSign::Positive)
    );
}

/// Arm the allocator after the root authority defers and refuse each buffer
/// needed to lift the polynomial. A fresh query may still use the same root.
#[test]
fn output_axis_lift_reports_unavailable_storage_and_retries() {
    let sources = [sqrt2()];
    let tensor = on_axis(1, 0, ints(&[0, 1]));
    for hook in [
        (|| REFUSAL.set(Some((2 * size_of::<usize>(), 0)))) as fn(),
        || REFUSAL.set(Some((2 * size_of::<Real>(), 1))),
    ] {
        let mut context = Context::strict();
        context.on_authority_return = Some(hook);
        let sign = dense_polynomial_tuple_sign_owned(tensor.clone(), &sources, &context).unwrap();
        assert_eq!(
            sign,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(context.authority_calls.get(), 1);
    }
    assert_eq!(
        dense_polynomial_tuple_sign(&tensor, &sources, &Context::strict()).unwrap(),
        Classification::Decided(RealSign::Positive)
    );
}
