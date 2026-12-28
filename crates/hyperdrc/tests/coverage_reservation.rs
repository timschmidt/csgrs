//! Reject one cover allocation in a warm paste or mask check, then retry.
//! The test allocator affects only this integration binary and the thread
//! consuming the feature. All native inputs are ordinary small squares.

use hyperdrc::checks::{paste_overhang_from_features, solder_mask_expansion_from_features};
use hyperdrc::geometry::{polygon_to_profile, rect_polygon};
use hyperdrc::{PcbRegion, Scalar};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

thread_local! {
    /// Arm only after the check asks for the first feature. Constant
    /// initialization and a drop-free cell keep this guard allocation free.
    static DENY_COVER: Cell<bool> = const { Cell::new(false) };
}

/// Delegate to System except for the first allocation large enough
/// to store both a source region and its optional offset.
struct CoverAllocator;

// SAFETY: All successful requests use System with the caller's layout.
// The failure path returns null without acquiring storage or unwinding.
unsafe impl GlobalAlloc for CoverAllocator {
    /// Ignore small diagnostic and metadata allocations. Clear the flag
    /// before returning null so the failure can be reported normally.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if layout.size() >= 2 * size_of::<PcbRegion>()
            && DENY_COVER
                .try_with(|flag| flag.replace(false))
                .unwrap_or(false)
        {
            return std::ptr::null_mut();
        }
        unsafe { System.alloc(layout) }
    }

    /// Each non-null pointer came from System with this same layout.
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) }
    }
}

/// Install the denial guard only for this test executable.
#[global_allocator]
static ALLOCATOR: CoverAllocator = CoverAllocator;

/// Require exactly one blocker in rule-specific layer order. The same
/// owners and predicates must produce a clean check before and after.
#[test]
fn cover_reservation_is_fallible_and_retryable() {
    let land = polygon_to_profile(rect_polygon([0., 0.], [4., 4.], 0.), None);
    let zero = Scalar::zero();
    for paste in [true, false] {
        let run = |deny| {
            let regions = std::iter::once(&land).inspect(|_| DENY_COVER.set(deny));
            let rows = if paste {
                paste_overhang_from_features("P", &land, "C", regions, &zero, &zero)
            } else {
                solder_mask_expansion_from_features("C", regions, "M", &land, &zero, &zero)
            };
            assert!(!DENY_COVER.replace(false));
            rows
        };
        assert!(run(false).is_empty());
        let rows = run(true);
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert_eq!(rows[0].layers, if paste { ["P", "C"] } else { ["C", "M"] });
        let reason = rows[0].message.as_deref().unwrap();
        assert!(
            reason.contains("coverage-components") && reason.contains("reservation"),
            "{reason}"
        );
        assert!(rows[0].locations.is_empty() && rows[0].polygons.is_empty());
        assert!(run(false).is_empty());
    }
}
