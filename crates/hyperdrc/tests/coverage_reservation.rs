//! Reject cover, spatial or aggregate reservations on warm owners, then retry.
//! The test allocator affects only this integration binary and the thread
//! running the selected check. Inputs use ordinary squares and round drills.

use hyperdrc::checks::{paste_overhang_from_features, solder_mask_expansion_from_features};
use hyperdrc::geometry::{polygon_to_profile, rect_polygon};
use hyperdrc::{PcbRegion, Scalar};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

thread_local! {
    /// Arm at iterator yield or before aggregating warmed owners. Constant
    /// initialization and a drop-free cell keep this guard allocation free.
    static DENY_LARGE: Cell<bool> = const { Cell::new(false) };
    /// Byte size and ordinal of the matching allocation to refuse.
    /// A zero ordinal disables the probe on this thread.
    static DENY_MATCH: Cell<(usize, usize)> = const { Cell::new((0, 0)) };
}

/// Delegate to System except for a selected allocation or the first
/// allocation large enough to store a source region and its offset.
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
        if DENY_MATCH
            .try_with(|flag| {
                let (bytes, remaining) = flag.get();
                if remaining == 0 || layout.size() != bytes {
                    return false;
                }
                flag.set((bytes, remaining - 1));
                remaining == 1
            })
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

/// One square straddles four cells. Repeated covers fill four buckets
/// and cause duplicate hits before the candidate list is deduplicated.
/// Arm only after consuming all features, on already validated geometry.
fn spatial_denial(bytes: usize, ordinal: usize, operation: &str) {
    let land = polygon_to_profile(rect_polygon([0., 0.], [4., 4.], 0.), None);
    let zero = Scalar::zero();
    let run = |deny| {
        let features = std::iter::repeat_n(&land, 128).chain(std::iter::from_fn(|| {
            if deny {
                DENY_MATCH.set((bytes, ordinal));
            }
            None
        }));
        let rows = paste_overhang_from_features("P", &land, "C", features, &zero, &zero);
        assert_eq!(DENY_MATCH.replace((0, 0)).1, 0);
        rows
    };
    assert!(run(false).is_empty());
    let rows = run(true);
    assert_eq!(rows.len(), 1);
    let row = &rows[0];
    assert_eq!(row.check, "geometry-uncertainty");
    assert_eq!(row.layers, ["P", "C"]);
    let reason = row.message.as_deref().unwrap();
    assert!(
        reason.contains(operation) && reason.contains("reservation"),
        "{reason}"
    );
    assert!(row.locations.is_empty() && row.polygons.is_empty());
    assert!(run(false).is_empty());
}

/// Deny the 128 positive spans used to size the spatial grid.
#[test]
fn spatial_spans_reject_denial() {
    spatial_denial(128 * size_of::<f64>(), 1, "spatial-spans");
}

/// Deny the first cell's list of 128 source indexes after stride selection.
#[test]
fn spatial_bucket_rejects_denial() {
    spatial_denial(128 * size_of::<usize>(), 2, "spatial-bucket");
}

/// Deny the second set of 128 hits, after one full bucket was visited.
#[test]
fn spatial_candidates_reject_denial() {
    spatial_denial(
        256 * size_of::<usize>(),
        if size_of::<usize>() == 4 { 2 } else { 1 },
        "spatial-candidates",
    );
}

/// Board and extra drills use one native disk index. A failed enclosure
/// buffer cannot erase the overlap across those two source lists.
#[test]
fn drill_bounds_reject_denial() {
    use hyperdrc::{checks::drill_spacing, geometry::Rect, kicad::DrillFeature};
    let hole = |x: i32| DrillFeature {
        location: [Scalar::from(x), Scalar::zero()],
        diameter: Scalar::from(2),
        net: None,
        plated: false,
    };
    let drills: Vec<_> = (0..36).map(|i| hole(10 * i)).collect();
    let extra = [hole(1)];
    let run = || drill_spacing(&drills, &extra, &Scalar::zero());
    let control = run();
    assert_eq!(control.len(), 1);
    assert_eq!(control[0].check, "drill-spacing");
    assert_eq!(control[0].locations, [[0., 0.], [1., 0.]]);
    DENY_MATCH.set((37 * size_of::<Option<Rect<f64>>>(), 1));
    let rejected = run();
    assert_eq!(DENY_MATCH.replace((0, 0)).1, 0);
    assert_eq!(rejected.len(), 1);
    assert_eq!(rejected[0].check, "geometry-uncertainty");
    assert_eq!(rejected[0].layers, ["drills"]);
    assert!(
        rejected[0]
            .message
            .as_deref()
            .unwrap()
            .contains("spatial-bounds")
    );
    let retry = run();
    assert_eq!(retry.len(), 1);
    assert_eq!(retry[0].check, control[0].check);
    assert_eq!(retry[0].locations, control[0].locations);
}

/// Deny growth after eight independent uncovered components. The
/// check must reject the partial warning and retry all nine shapes.
#[test]
fn residual_shapes_reject_denial() {
    use hyperdrc::{geometry::polygons_to_profile, report::ViolationPolygon};
    let subject = polygons_to_profile(
        (0..9)
            .map(|i| rect_polygon([10. * f64::from(i), 0.], [4., 4.], 0.))
            .collect(),
        None,
    );
    let run =
        || paste_overhang_from_features("P", &subject, "C", [], &Scalar::zero(), &Scalar::zero());
    let control = run();
    assert_eq!(control.len(), 1);
    assert_eq!(control[0].check, "paste-aperture-overhang");
    assert_eq!(control[0].polygons.len(), 9);
    DENY_MATCH.set((16 * size_of::<ViolationPolygon>(), 1));
    let rejected = run();
    assert_eq!(DENY_MATCH.replace((0, 0)).1, 0);
    assert_eq!(rejected.len(), 1);
    assert_eq!(rejected[0].check, "geometry-uncertainty");
    assert_eq!(rejected[0].layers, ["P", "C"]);
    assert!(
        rejected[0]
            .message
            .as_deref()
            .unwrap()
            .contains("material-shapes")
    );
    assert!(rejected[0].polygons.is_empty());
    let retry = run();
    assert_eq!(retry.len(), 1);
    assert_eq!(retry[0].check, control[0].check);
    assert_eq!(retry[0].polygons.len(), 9);
    for (a, b) in retry[0].polygons.iter().zip(&control[0].polygons) {
        assert_eq!(a.area, 16.);
        assert_eq!(a.exterior, b.exterior);
        assert!(a.holes.is_empty());
    }
}

/// The profile list precedes index construction. Refusing its first
/// large allocation must not turn two coincident apertures into one.
#[test]
fn native_profiles_reject_denial() {
    use hyperdrc::{checks::paste_aperture_spacing, geometry::polygons_to_profile};
    let subject = polygons_to_profile(
        (0..128)
            .map(|i| rect_polygon([10. * f64::from(i.max(1)), 0.], [4., 4.], 0.))
            .collect(),
        None,
    );
    let run = || paste_aperture_spacing("P", &subject, &Scalar::zero(), &Scalar::zero());
    let control = run();
    assert_eq!(control.len(), 2);
    for (i, row) in control.iter().enumerate() {
        assert_eq!(row.island_index, Some(i));
        assert_eq!(row.check, "paste-aperture-spacing");
        assert_eq!(row.polygons.len(), 1);
        assert_eq!(row.polygons[0].area, 16.);
    }
    DENY_LARGE.set(true);
    let rejected = run();
    assert!(!DENY_LARGE.replace(false));
    assert_eq!(rejected.len(), 1);
    assert_eq!(rejected[0].check, "geometry-uncertainty");
    assert_eq!(rejected[0].layers, ["P"]);
    assert!(
        rejected[0]
            .message
            .as_deref()
            .unwrap()
            .contains("native-profiles"),
        "{rejected:?}"
    );
    let retry = run();
    assert_eq!(retry.len(), 2);
    for (actual, expected) in retry.iter().zip(&control) {
        assert_eq!(actual.check, expected.check);
        assert_eq!(actual.island_index, expected.island_index);
        assert_eq!(actual.polygons[0].exterior, expected.polygons[0].exterior);
    }
}
