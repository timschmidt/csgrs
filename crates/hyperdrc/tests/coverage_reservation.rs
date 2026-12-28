//! Refuse selected reservations during PCB construction, checks and reporting.
//! Each probe affects only this integration binary and the calling thread.
//! Rebuild failed owners or retry failed views from unchanged native geometry.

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

/// Refuse one output buffer and require the original allocator cause,
/// including layer attribution where the owner has metadata.
fn report_denial<T: std::fmt::Debug>(
    size: usize,
    operation: &str,
    layer: Option<&str>,
    attempt: impl FnOnce() -> Result<T, hyperdrc::PcbGeometryUncertainty>,
) {
    DENY_MATCH.set((size, 1));
    let result = attempt();
    assert_eq!(DENY_MATCH.replace((0, 0)).1, 0, "untested allocation");
    let error = result.unwrap_err();
    assert_eq!(error.operation, operation, "{error}");
    assert_eq!(error.source.as_deref(), layer);
    assert!(
        matches!(
            error.cause,
            Some(hyperdrc::PcbGeometryCause::Reservation(_))
        ),
        "{error}"
    );
    assert!(std::error::Error::source(&error).is_some());
}

/// Report a warm sampled circle with the authored resolution intact
/// after refusal of the owned exterior copy.
#[test]
fn cached_ring_copy_rejects_denial() {
    use hyperdrc::{LayerMetadata, PcbRegionExt, geometry::circle_polygon};
    let region = polygon_to_profile(
        circle_polygon([0., 0.], 2., 256),
        Some(LayerMetadata {
            name: "disk".into(),
        }),
    );
    let view = region.try_to_multipolygon().unwrap();
    report_denial(
        257 * size_of::<[f64; 2]>(),
        "report-projection",
        Some("disk"),
        || region.try_to_multipolygon(),
    );
    let retry = region.try_to_multipolygon().unwrap();
    assert_eq!(view, retry);
    assert_eq!(retry.0[0].exterior().0.len(), 257);
    assert_eq!(retry.0[0].try_area().unwrap(), region.try_area().unwrap());
}

/// Retain each occurrence across both a cold aggregate reservation
/// failure and a refused warm result copy. Native union area counts once.
#[test]
fn aggregate_report_copy_rejects_denial() {
    use hyperdrc::{
        PcbRegionExt,
        geometry::Polygon,
        kicad::{BoardModel, CopperFeature, CopperKind},
    };
    let region = polygon_to_profile(rect_polygon([0., 0.], [4., 4.], 0.), None);
    let board = BoardModel {
        source: "repeated".into(),
        copper: vec![
            CopperFeature {
                layer: "F.Cu".into(),
                net: None,
                kind: CopperKind::Pad,
                region,
                location: [0.into(), 0.into()]
            };
            8
        ],
        drills: vec![],
        board_outline: None,
        panel_features: None,
    };
    let all = board.all_copper().unwrap();
    for _ in 0..2 {
        report_denial(
            8 * size_of::<Polygon>(),
            "report-projection",
            Some("KiCad copper"),
            || all.try_to_multipolygon(),
        );
        assert_eq!(all.try_area().unwrap(), Scalar::from(16));
        let view = all.try_to_multipolygon().unwrap();
        assert_eq!(view.0.len(), 8);
        assert!(
            view.0
                .iter()
                .all(|p| p.try_area().unwrap() == Scalar::from(16))
        );
    }
}

/// A rejected ring after a qualifying square must discard the prefix.
/// Equality at the cutoff skips both drawings entirely.
#[test]
fn violation_ring_copy_rejects_denial() {
    use hyperdrc::geometry::{MultiPolygon, circle_polygon, multipolygon_to_shapes_scalar};
    let view = MultiPolygon(vec![
        rect_polygon([0., 0.], [4., 4.], 0.),
        circle_polygon([10., 0.], 2., 256),
    ]);
    let zero = Scalar::zero();
    let run = || multipolygon_to_shapes_scalar(&view, &zero);
    assert_eq!(run().unwrap().len(), 2);
    let bytes = 257 * size_of::<[f64; 2]>();
    DENY_MATCH.set((bytes, 1));
    let below = multipolygon_to_shapes_scalar(&view, &Scalar::from(16));
    assert_eq!(DENY_MATCH.replace((0, 0)).1, 1);
    assert!(below.unwrap().is_empty());
    report_denial(bytes, "report-area-filter", None, run);
    let retry = run().unwrap();
    assert_eq!(retry.len(), 2);
    assert_eq!(retry[0].area, 16.);
    assert_eq!(retry[1].exterior.len(), 257);
}

/// A filter refusal while appending the ninth repeated occurrence must
/// leave the original list and its cached integrals usable.
#[test]
fn violation_shape_list_rejects_denial() {
    use hyperdrc::{
        geometry::{MultiPolygon, multipolygon_to_shapes_scalar},
        report::ViolationPolygon,
    };
    let view = MultiPolygon(vec![rect_polygon([0., 0.], [4., 4.], 0.); 9]);
    let run = || multipolygon_to_shapes_scalar(&view, &Scalar::zero());
    assert_eq!(run().unwrap().len(), 9);
    report_denial(
        16 * size_of::<ViolationPolygon>(),
        "report-area-filter",
        None,
        run,
    );
    let retry = run().unwrap();
    assert_eq!(retry.len(), 9);
    assert!(retry.iter().all(|shape| shape.area == 16.));
}

/// Reserving native owners is part of construction. A failed owner
/// must reject later queries, while rebuilding from the sources succeeds.
#[test]
fn polygon_owner_list_rejects_denial() {
    use hyperdrc::{LayerMetadata, geometry::polygons_to_profile};
    let square = rect_polygon([0., 0.], [4., 4.], 0.);
    let make = |polygons| {
        polygons_to_profile(
            polygons,
            Some(LayerMetadata {
                name: "lands".into(),
            }),
        )
    };
    let inputs = vec![square.clone(); 128];
    report_denial(
        128 * size_of::<usize>(),
        "region-area",
        Some("lands"),
        || make(inputs).try_area(),
    );
    assert_eq!(
        make(vec![square; 128]).try_area().unwrap(),
        Scalar::from(16)
    );
}

/// Use an already decomposed native union, so denying the outer
/// polygon list happens before converting any component to a ring.
#[test]
fn generated_polygon_list_rejects_denial() {
    use hyperdrc::{
        PcbRegionExt,
        geometry::{Polygon, polygons_to_profile},
    };
    let disjoint = polygons_to_profile(
        (0..13)
            .map(|i| rect_polygon([10. * f64::from(i), 0.], [4., 4.], 0.))
            .collect(),
        None,
    );
    let native = PcbRegion::new(disjoint.try_into_native().unwrap(), None);
    assert!(
        paste_overhang_from_features("P", &native, "C", [], &Scalar::zero(), &Scalar::from(16))
            .is_empty()
    );
    report_denial(13 * size_of::<Polygon>(), "report-projection", None, || {
        native.try_to_multipolygon()
    });
    let view = native.try_to_multipolygon().unwrap();
    assert_eq!(view.0.len(), 13);
    assert_eq!(native.try_to_multipolygon().unwrap(), view);
    assert_eq!(native.try_area().unwrap(), Scalar::from(208));
}

/// Copy each interior ring in source order. A refused hole table
/// blocks the drawing or violation independently of native area.
#[test]
fn report_holes_reject_denial() {
    use hyperdrc::{
        PcbRegionExt,
        geometry::{LineString, Polygon, multipolygon_to_shapes_scalar},
    };
    let exterior = rect_polygon([0., 0.], [80., 8.], 0.).exterior().clone();
    let holes: Vec<_> = (-7..=7)
        .map(|i| {
            rect_polygon([4. * f64::from(i), 0.], [2., 2.], 0.)
                .exterior()
                .clone()
        })
        .collect();
    let region = polygon_to_profile(Polygon::new(exterior, holes.clone()), None);
    let view = region.try_to_multipolygon().unwrap();
    assert_eq!(view.0[0].interiors(), holes);
    assert_eq!(view.0[0].try_area().unwrap(), Scalar::from(580));
    report_denial(
        15 * size_of::<LineString>(),
        "report-projection",
        None,
        || region.try_to_multipolygon(),
    );
    assert_eq!(region.try_to_multipolygon().unwrap(), view);
    let run = || multipolygon_to_shapes_scalar(&view, &Scalar::zero());
    report_denial(
        15 * size_of::<Vec<[f64; 2]>>(),
        "report-area-filter",
        None,
        run,
    );
    let shapes = run().unwrap();
    assert_eq!(shapes.len(), 1);
    assert_eq!(shapes[0].area, 580.);
    assert_eq!(shapes[0].holes.len(), 15);
    for (ring, expected) in shapes[0].holes.iter().zip(&holes) {
        assert!(
            ring.iter()
                .copied()
                .eq(expected.coords().map(|p| [p.x, p.y]))
        );
    }
}

/// The first two squares share an edge. The remaining sixteen need
/// separate contours. Neither table refusal permits a partial union.
#[test]
fn rectangle_compaction_rejects_denial() {
    use hypercurve::{Aabb2, Contour2, CurveRegion2};
    use hyperdrc::geometry::polygons_to_profile;
    let inputs = || {
        (0..18)
            .map(|i| {
                let x = if i == 1 { 4. } else { 10. * f64::from(i) };
                rect_polygon([x, 0.], [4., 4.], 0.)
            })
            .collect()
    };
    for bytes in [
        16 * size_of::<(Aabb2, Option<&CurveRegion2>)>(),
        17 * size_of::<Contour2>(),
    ] {
        let polygons = inputs();
        report_denial(bytes, "region-area", None, || {
            polygons_to_profile(polygons, None).try_area()
        });
    }
    let retry = polygons_to_profile(inputs(), None);
    assert_eq!(retry.try_area().unwrap(), Scalar::from(288));
    assert_eq!(
        retry
            .try_into_native()
            .unwrap()
            .material_components()
            .unwrap()
            .len(),
        17
    );
}

/// Exercise the sparse grid with one piece per layer. Refusing an
/// outer buffer must block the batch and leave all layer owners reusable.
fn density_denial(bytes: usize, operation: &str) {
    let land = polygon_to_profile(rect_polygon([0.; 2], [4.; 2], 0.), None);
    let layers: Vec<_> = (0..37).map(|i| (format!("L{i}"), land.clone())).collect();
    let side = Scalar::from(4);
    let limit = Scalar::from(3);
    let minimum = Scalar::zero();
    let run = || hyperdrc::checks::local_copper_density_readiness(&layers, &side, &limit, &minimum);
    assert!(run().is_empty());
    DENY_MATCH.set((layers.len() * bytes, 1));
    let rows = run();
    assert_eq!(DENY_MATCH.replace((0, 0)).1, 0);
    assert_eq!(rows.len(), 1);
    let row = &rows[0];
    assert_eq!(row.check, "geometry-uncertainty");
    assert_eq!(
        row.layers,
        layers
            .iter()
            .map(|(name, _)| name.as_str())
            .collect::<Vec<_>>()
    );
    assert!(row.locations.is_empty() && row.polygons.is_empty());
    let reason = row.message.as_deref().unwrap();
    assert!(
        reason.contains(operation) && reason.contains("reservation"),
        "{reason}"
    );
    assert!(run().is_empty());
}

/// The grid stores three arbitrary-size indices and a containment
/// flag per piece. This storage must be available before walking cells.
#[test]
fn density_spans_reject_denial() {
    let index = Scalar::zero().floor_certified().unwrap();
    let span = (index.clone(), index.clone(), index, false);
    density_denial(size_of_val(&span), "density-grid-spans");
}

/// Refuse the one queued position per component before the sweep.
#[test]
fn density_queue_rejects_denial() {
    let index = Scalar::zero().floor_certified().unwrap();
    density_denial(
        size_of_val(&(index.clone(), index, 0usize)),
        "density-grid-queue",
    );
}

/// The per-layer accumulator must be available before the first window.
#[test]
fn density_totals_reject_denial() {
    density_denial(size_of::<Scalar>(), "density-grid-totals");
}

/// The ordered layer names are needed even for a failed comparison.
#[test]
fn density_names_reject_denial() {
    density_denial(size_of::<&str>(), "copper-layer-names");
}

/// Refuse the second findings allocation. The first four completed
/// warnings must be discarded, and all eight returned on a fresh run.
#[test]
fn density_findings_reject_denial() {
    let layer = |x, width| polygon_to_profile(rect_polygon([x, 0.], [width, 4.], 0.), None);
    let layers = [("A".into(), layer(-1., 2.)), ("B".into(), layer(0., 4.))];
    let run = || {
        hyperdrc::checks::local_copper_density_readiness(&layers, &1.into(), &3.into(), &0.into())
    };
    let warm = run();
    assert_eq!(warm.len(), 8);
    assert!(
        warm.iter()
            .all(|row| row.check == "local-copper-density-readiness")
    );
    DENY_MATCH.set((size_of_val(&warm[..]), 1));
    let rows = run();
    assert_eq!(DENY_MATCH.replace((0, 0)).1, 0);
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].check, "geometry-uncertainty");
    assert_eq!(rows[0].layers, ["A", "B"]);
    assert!(
        rows[0]
            .message
            .as_deref()
            .unwrap()
            .contains("density-grid-findings")
    );
    assert_eq!(
        serde_json::to_vec(&run()).unwrap(),
        serde_json::to_vec(&warm).unwrap()
    );
}
