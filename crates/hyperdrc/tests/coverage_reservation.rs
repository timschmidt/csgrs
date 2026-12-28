//! Reject one cover or aggregate reservation on warm owners, then retry.
//! The test allocator affects only this integration binary and the thread
//! running the selected check. All native inputs are ordinary small squares.

use hyperdrc::checks::{paste_overhang_from_features, solder_mask_expansion_from_features};
use hyperdrc::geometry::{polygon_to_profile, rect_polygon};
use hyperdrc::{PcbRegion, Scalar};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

thread_local! {
    /// Arm at iterator yield or before aggregating warmed owners. Constant
    /// initialization and a drop-free cell keep this guard allocation free.
    static DENY_LARGE: Cell<bool> = const { Cell::new(false) };
}

/// Delegate to System except for the first allocation large enough
/// to store both a source region and its optional offset.
struct RegionAllocator;

// SAFETY: All successful requests use System with the caller's layout.
// The failure path returns null without acquiring storage or unwinding.
unsafe impl GlobalAlloc for RegionAllocator {
    /// Ignore small diagnostic and metadata allocations. Clear the flag
    /// before returning null so the failure can be reported normally.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if layout.size() >= 2 * size_of::<PcbRegion>()
            && DENY_LARGE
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
static ALLOCATOR: RegionAllocator = RegionAllocator;

/// Require exactly one blocker in rule-specific layer order. The same
/// owners and predicates must produce a clean check before and after.
#[test]
fn cover_reservation_is_fallible_and_retryable() {
    let land = polygon_to_profile(rect_polygon([0., 0.], [4., 4.], 0.), None);
    let zero = Scalar::zero();
    for paste in [true, false] {
        let run = |deny| {
            let regions = std::iter::once(&land).inspect(|_| DENY_LARGE.set(deny));
            let rows = if paste {
                paste_overhang_from_features("P", &land, "C", regions, &zero, &zero)
            } else {
                solder_mask_expansion_from_features("C", regions, "M", &land, &zero, &zero)
            };
            assert!(!DENY_LARGE.replace(false));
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

/// A previously aggregated pair still has two authored report leaves.
/// Deny the storage for three occurrences on the next union. The
/// original owners must remain valid on a fresh attempt.
#[test]
fn aggregate_leaves_are_fallible_and_retryable() {
    use hyperdrc::kicad::{BoardModel, CopperFeature, CopperKind};
    use hyperdrc::{PcbGeometryCause, PcbRegionExt};
    let land = polygon_to_profile(rect_polygon([0., 0.], [4., 4.], 0.), None);
    let feature = |region| CopperFeature {
        layer: "F.Cu".into(),
        net: None,
        kind: CopperKind::Pad,
        region,
        location: [Scalar::zero(), Scalar::zero()],
    };
    let mut board = BoardModel {
        source: "nested".into(),
        copper: vec![feature(land.clone()), feature(land)],
        drills: vec![],
        board_outline: None,
        panel_features: None,
    };
    let pair = board.all_copper().unwrap();
    assert_eq!(pair.try_to_multipolygon().unwrap().0.len(), 2);
    board.copper[0] = feature(pair);
    for layered in [false, true] {
        let run = || {
            if layered {
                board
                    .copper_layers(&[])
                    .map(|mut layers| layers.pop().unwrap().1)
            } else {
                board.all_copper()
            }
        };
        assert_eq!(run().unwrap().try_area().unwrap(), Scalar::from(16));
        DENY_LARGE.set(true);
        let denied = run();
        assert!(!DENY_LARGE.replace(false));
        let error = denied.unwrap_err();
        assert_eq!(error.operation, "aggregate-sources");
        assert_eq!(
            error.source.as_deref(),
            Some(if layered {
                "KiCad F.Cu"
            } else {
                "KiCad copper"
            })
        );
        assert!(matches!(
            error.cause,
            Some(PcbGeometryCause::Reservation(_))
        ));
        assert!(std::error::Error::source(&error).is_some());
        assert!(error.detail.contains("3 entries"), "{error}");
        let retried = run().unwrap();
        assert_eq!(retried.try_area().unwrap(), Scalar::from(16));
        assert_eq!(retried.try_to_multipolygon().unwrap().0.len(), 3);
    }

    // The layer result must reserve all three owners before returning
    // any layer. Retrying the same nonlexical input must restore order.
    board.copper[1].layer = "B.Cu".into();
    let mut inner = board.copper[1].clone();
    inner.layer = "In1.Cu".into();
    board.copper.push(inner);
    DENY_LARGE.set(true);
    let denied = board.copper_layers(&[]);
    assert!(!DENY_LARGE.replace(false));
    let error = denied.unwrap_err();
    assert_eq!(error.operation, "copper-layers");
    assert_eq!(error.source.as_deref(), Some("nested"));
    assert!(matches!(
        error.cause,
        Some(PcbGeometryCause::Reservation(_))
    ));
    let layers = board.copper_layers(&[]).unwrap();
    assert_eq!(
        layers
            .iter()
            .map(|(layer, _)| layer.as_str())
            .collect::<Vec<_>>(),
        ["B.Cu", "F.Cu", "In1.Cu"]
    );
    for ((_, region), count) in layers.iter().zip([1, 2, 1]) {
        assert_eq!(region.try_to_multipolygon().unwrap().0.len(), count);
    }
}
