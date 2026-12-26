//! Refuse a selected cubic row in isolation and retry the same crossing.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    BezierContactFailure, CubicBezier, LineCubicBezierAlgebraicSupportRoot,
    LineCubicBezierArrangementError, LinePathSegment, arrange_line_segments_with_cubic_beziers,
};
use hyperreal::Real;
use hypersolve::AlgebraicRootRepresentation;

thread_local! {
    /// Refuse one allocation of the exact row layout on the requesting thread.
    static ROW: Cell<Option<Layout>> = const { Cell::new(None) };
}

/// Inject one allocation failure in this integration binary.
struct ContactAllocator;

/// Use system allocation outside the targeted reservation.
#[global_allocator]
static ALLOCATOR: ContactAllocator = ContactAllocator;

// SAFETY: Only the refused request returns null. All successful allocations
// and their matching deallocations reach System with unchanged layouts.
unsafe impl GlobalAlloc for ContactAllocator {
    /// Disarm before returning null so diagnostics and retries can allocate.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if ROW
            .try_with(|row| row.get() == Some(layout) && row.take().is_some())
            .unwrap_or(false)
        {
            std::ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }

    /// Return each successful allocation to its original allocator.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

/// The sole root of 2t³−1 in [0,1] requires one solver selection and
/// one retained visit. Neither refusal can remove the crossing.
#[test]
fn refused_contact_row_and_retry() {
    let p = |x: i32, y: i32| Point2::new(Real::from(x), Real::from(y));
    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
    let lines = [LinePathSegment::new(p(0, 1), p(3, 1), PredicatePolicy::STRICT).unwrap()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let schedule = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        for layout in [
            Layout::new::<AlgebraicRootRepresentation>(),
            Layout::new::<LineCubicBezierAlgebraicSupportRoot>(),
        ] {
            ROW.set(Some(layout));
            let result = schedule();
            let remaining = ROW.take();
            assert!(remaining.is_none());
            assert_eq!(
                result.unwrap_err(),
                LineCubicBezierArrangementError::ContactFailure(
                    BezierContactFailure::StorageUnavailable
                )
            );
            assert_eq!(schedule().unwrap().algebraic_breakpoints.len(), 1);
        }
    }
}
