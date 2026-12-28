//! Native paste and mask measurements, profile identity and report limits.

use super::coverage_regressions::remote;
use super::*;
use crate::geometry::{empty_profile, regions_to_profile};
use crate::scalar::scalar;

/// A one-unit high aperture centered at the given horizontal position.
fn strip(x: f64, width: f64) -> PcbRegion {
    polygon_to_profile(rect_polygon([x, 0.], [width, 1.], 0.), None)
}

/// Retain the same ordered sources whether or not a report is available.
fn mixed() -> PcbRegion {
    regions_to_profile(&[&strip(-4., 1.), &remote(), &strip(4., 1.)], None).unwrap()
}

/// Require the original first and third indices on either side of the disk.
/// A necessary refusal must occupy the middle slot.
fn neighbors(hits: &[Violation], check: &str, failure: bool) {
    assert_eq!(hits.len(), if failure { 3 } else { 2 }, "{hits:?}");
    if failure {
        assert_eq!(hits[1].check(), "geometry-uncertainty", "{hits:?}");
    }
    for (v, index) in [(&hits[0], 0), (hits.last().unwrap(), 2)] {
        assert_eq!(v.check(), check, "{hits:?}");
        assert_eq!(v.severity(), Severity::Warning);
        assert_eq!(v.island_index(), Some(index));
        assert!(!v.polygons().is_empty());
    }
}

/// A disk of diameter two passes at equality without a finite projection.
#[test]
fn native_minimum_at_equality() {
    let parts = mixed();
    neighbors(
        &minimum_paste_aperture("P", &parts, &2.into(), &0.into()),
        "minimum-paste-aperture",
        false,
    );
    neighbors(
        &minimum_mask_opening("M", &parts, &2.into(), &0.into()),
        "minimum-mask-opening",
        false,
    );
}

/// A report for the narrow disk is necessary only under the larger limit.
#[test]
fn refused_minimum_report_is_local() {
    let parts = mixed();
    neighbors(
        &minimum_paste_aperture("P", &parts, &3.into(), &0.into()),
        "minimum-paste-aperture",
        true,
    );
    neighbors(
        &minimum_mask_opening("M", &parts, &3.into(), &0.into()),
        "minimum-mask-opening",
        true,
    );
}

/// The area-half triangle has unavailable native bounds. Exclude it
/// by area before requiring any of the width measurements.
#[test]
fn area_exclusion_needs_no_bounds() {
    let triangle = polygon_to_profile(crate::bounds_regressions::uncertain_bounds_polygon(), None);
    assert!(minimum_paste_aperture("P", &triangle, &2.into(), &1.into()).is_empty());
    assert!(minimum_mask_opening("M", &triangle, &2.into(), &1.into()).is_empty());
}

/// An aperture sharing just one edge has no material intersection.
/// A negative area limit cannot turn that contact into full coverage.
#[test]
fn ratio_requires_material_contact() {
    let pad = strip(0., 1.);
    let touch = strip(1., 1.);
    let negative = Scalar::from(-1);
    for v in [
        paste_aperture_ratio("P", &touch, "C", &pad, &0.into(), &0.into(), &negative),
        solder_mask_opening_ratio_readiness(
            "C",
            &pad,
            "M",
            &touch,
            &0.into(),
            &0.into(),
            &negative,
        ),
    ] {
        assert!(v.is_empty(), "{v:?}");
    }
}

/// An exact disk covers itself with ratio one. The two other pads lack openings.
#[test]
fn matching_disk_needs_no_ratio_marker() {
    let pads = mixed();
    let disk = remote();
    neighbors(
        &paste_aperture_ratio("P", &disk, "C", &pads, &1.into(), &1.into(), &0.into()),
        "paste-aperture-ratio",
        false,
    );
    neighbors(
        &solder_mask_opening_ratio_readiness(
            "C",
            &pads,
            "M",
            &disk,
            &1.into(),
            &1.into(),
            &0.into(),
        ),
        "solder-mask-opening-ratio-readiness",
        false,
    );
}

/// Each failing ratio identifies the copper profile. Only the remote
/// pad lacks a finite marker, even under an enclosing preview policy.
#[test]
fn independent_ratio_reports() {
    let pads = mixed();
    let empty = empty_profile(None);
    let run = || {
        let paste = paste_aperture_ratio("P", &empty, "C", &pads, &1.into(), &1.into(), &0.into());
        neighbors(&paste, "paste-aperture-ratio", true);
        assert_eq!(paste[1].layers(), ["P", "C"]);
        let mask = solder_mask_opening_ratio_readiness(
            "C",
            &pads,
            "M",
            &empty,
            &1.into(),
            &1.into(),
            &0.into(),
        );
        neighbors(&mask, "solder-mask-opening-ratio-readiness", true);
        assert_eq!(mask[1].layers(), ["C", "M"]);
    };
    run();
    hypercurve::CurvePreviewOptions::try_approximate_512(1.0, 1.0)
        .unwrap()
        .evaluate(run);
}

/// The unsupported marker for one expanded pad preserves both ordinary
/// missing-relief reports and the original copper indices.
#[test]
fn independent_relief_reports() {
    let v = solder_mask_annular_ring_readiness(
        "C",
        &mixed(),
        "M",
        &empty_profile(None),
        &scalar("0.125"),
        &0.into(),
    );
    neighbors(&v, "solder-mask-annular-ring-readiness", true);
    assert_eq!(v[1].layers(), ["C", "M"]);
}

/// Two ordinary squares have a one-eighth gap. Inserting an isolated
/// unreportable disk must preserve both directed paste findings.
#[test]
fn isolated_disk_does_not_block_paste_spacing() {
    let paste = regions_to_profile(&[&strip(0., 1.), &remote(), &strip(1.125, 1.)], None).unwrap();
    neighbors(
        &paste_aperture_spacing("P", &paste, &scalar("0.25"), &0.into()),
        "paste-aperture-spacing",
        false,
    );
}

/// Mask spacing and keepout each report the nearby pair once,
/// using the earlier source and their respective severities.
#[test]
fn isolated_disk_does_not_block_mask_pairs() {
    let mask = regions_to_profile(&[&remote(), &strip(0., 1.), &strip(1.125, 1.)], None).unwrap();
    for (hits, check, severity) in [
        (
            solder_mask_opening_spacing("M", &mask, &scalar("0.25"), &0.into()),
            "solder-mask-opening-spacing",
            Severity::Warning,
        ),
        (
            mask_island_keepout("M", &mask, &scalar("0.125"), &0.into()),
            "mask-island-keepout",
            Severity::Error,
        ),
    ] {
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].check(), check, "{hits:?}");
        assert_eq!(hits[0].severity(), severity);
        assert_eq!(hits[0].island_index(), Some(1));
        assert!(hits[0].total_area() > 0.);
    }
}

/// A zero-width opening preserves the source. The fallback must
/// measure the native disk without projecting it.
#[test]
fn sliver_fallback_skips_clear_disk() {
    let v = solder_mask_sliver("M", &remote(), &0.into(), &0.into());
    assert!(v.is_empty(), "{v:?}");
}

/// The oversized aperture covers one pad twice in area. Its duplicate
/// contributes once and the aperture overlapping exactly half is ineligible.
#[test]
fn full_openings_after_strict_contact_gate() {
    let pad = strip(0., 1.);
    let large = strip(0., 2.);
    let half = strip(1., 2.);
    let process = regions_to_profile(&[&large, &large, &half], None).unwrap();
    let limit = scalar("0.5");
    for hits in [
        paste_aperture_ratio("P", &process, "C", &pad, &2.into(), &2.into(), &limit),
        solder_mask_opening_ratio_readiness("C", &pad, "M", &process, &2.into(), &2.into(), &limit),
    ] {
        assert!(hits.is_empty(), "{hits:?}");
    }
}

/// A quarter-unit gap leaves only a shared boundary after the two
/// eighth-unit dilations. Even a negative area cutoff must stay clear.
#[test]
fn equal_spacing_is_just_contact() {
    let layer = regions_to_profile(&[&strip(0., 1.), &strip(1.25, 1.)], None).unwrap();
    let negative = Scalar::from(-1);
    for hits in [
        paste_aperture_spacing("P", &layer, &scalar("0.25"), &negative),
        solder_mask_opening_spacing("M", &layer, &scalar("0.25"), &negative),
        mask_island_keepout("M", &layer, &scalar("0.125"), &negative),
    ] {
        assert!(hits.is_empty(), "{hits:?}");
    }
}

/// A half-unit square survives the erosion of the central aperture
/// and the joined left and right neighbors. Each individual eroded
/// neighbor has only edge contact with the central square.
#[test]
fn paste_spacing_erodes_joined_neighbors() {
    let paste =
        regions_to_profile(&[&strip(0., 1.), &strip(-0.5, 1.), &strip(0.5, 1.)], None).unwrap();
    let hits = paste_aperture_spacing("P", &paste, &scalar("-0.5"), &0.into());
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert_eq!(hits[0].check(), "paste-aperture-spacing");
    assert_eq!(hits[0].island_index(), Some(0));
    assert_eq!(hits[0].polygons().len(), 1);
    assert_eq!(hits[0].total_area(), 0.25);
}

/// Coincident authored profiles remain distinct in spacing reviews.
/// The remote pair fails reporting without suppressing the local pair.
#[test]
fn failed_pair_preserves_a_later_mask_conflict() {
    let disk = remote();
    let land = strip(0., 1.);
    let layer = regions_to_profile(&[&disk, &disk, &land, &land], None).unwrap();
    let hits = solder_mask_opening_spacing("M", &layer, &0.into(), &0.into());
    assert_eq!(hits.len(), 2, "{hits:?}");
    assert_eq!(hits[0].check(), "geometry-uncertainty");
    assert_eq!(hits[0].layers(), ["M"]);
    assert_eq!(hits[1].check(), "solder-mask-opening-spacing");
    assert_eq!(hits[1].island_index(), Some(2));
    assert_eq!(hits[1].total_area(), 1.);
}

/// A terminal comparison at equality on the middle profile cannot
/// clear the review, or erase either independently measured aperture.
#[test]
fn unresolved_middle_area_is_local() {
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    let limit = Scalar::one()
        + crate::test_support::terminal_zero(&sine * &sine + &cosine * &cosine - Scalar::one());
    let layer =
        regions_to_profile(&[&strip(-4., 2.), &strip(0., 1.), &strip(4., 2.)], None).unwrap();
    neighbors(
        &minimum_mask_opening("M", &layer, &2.into(), &limit),
        "minimum-mask-opening",
        true,
    );
    neighbors(
        &paste_aperture_ratio(
            "P",
            &empty_profile(None),
            "C",
            &layer,
            &1.into(),
            &1.into(),
            &limit,
        ),
        "paste-aperture-ratio",
        true,
    );
}

/// A denied shared scope blocks all nine reviews, including inactive
/// relief and a warm profile cache. Retrying returns the original reports.
#[test]
fn opening_reviews_obey_denial_and_retry() {
    let layer = strip(0., 1.);
    let zero = Scalar::zero();
    let run = || {
        [
            minimum_mask_opening("M", &layer, &2.into(), &zero),
            minimum_paste_aperture("P", &layer, &2.into(), &zero),
            paste_aperture_ratio("P", &layer, "C", &layer, &zero, &zero, &zero),
            solder_mask_opening_ratio_readiness("C", &layer, "M", &layer, &zero, &zero, &zero),
            solder_mask_annular_ring_readiness("C", &layer, "M", &layer, &zero, &zero),
            solder_mask_sliver("M", &layer, &zero, &zero),
            solder_mask_opening_spacing("M", &layer, &zero, &zero),
            mask_island_keepout("M", &layer, &zero, &zero),
            paste_aperture_spacing("P", &layer, &zero, &zero),
        ]
    };
    let hits = run();
    assert!(
        hits[..4]
            .iter()
            .all(|v| v.len() == 1 && v[0].severity() == Severity::Warning)
    );
    assert!(hits[4..].iter().all(Vec::is_empty));
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for v in run() {
                assert_eq!(v.len(), 1, "{v:?}");
                assert_eq!(v[0].check(), "geometry-uncertainty");
            }
        },
    );
    assert!(denied.result.is_err());
    assert_eq!(
        serde_json::to_value(hits).unwrap(),
        serde_json::to_value(run()).unwrap()
    );
}

/// A retained zero-radius circle has empty material even though it
/// carries display vertices. It cannot supply a ratio denominator.
#[test]
fn empty_copper_profile_has_no_ratio() {
    let copper = polygon_to_profile(crate::geometry::circle_polygon([0., 0.], 0., 16), None);
    assert!(copper.try_is_empty().unwrap());
    let process = strip(0., 1.);
    let negative = Scalar::from(-1);
    for hits in [
        paste_aperture_ratio("P", &process, "C", &copper, &1.into(), &2.into(), &negative),
        solder_mask_opening_ratio_readiness(
            "C",
            &copper,
            "M",
            &process,
            &1.into(),
            &2.into(),
            &negative,
        ),
    ] {
        assert!(hits.is_empty(), "{hits:?}");
    }
}

/// A coarse ring underestimates the unit disk area. Retain its samples
/// after the native gate and refuse display area overflow only when needed.
#[test]
fn report_material_after_the_native_area_gate() {
    let disk = polygon_to_profile(crate::geometry::circle_polygon([0., 0.], 1., 16), None);
    let part = disk.native_profiles().unwrap()[0];
    let shapes = part.shapes_above("P", &scalar("3.13")).unwrap();
    assert_eq!(shapes.len(), 1);
    assert_eq!(shapes[0].exterior.len(), 17);
    assert!(shapes[0].area < 3.13);
    let huge = polygon_to_profile(rect_polygon([0., 0.], [1.0e200, 1.0e200], 0.), None);
    let part = huge.native_profiles().unwrap()[0];
    assert!(part.shapes_above("M", &scalar("1e401")).unwrap().is_empty());
    let err = part.shapes_above("M", &0.into()).unwrap_err();
    assert_eq!(err.operation, "report-area-filter");
    assert!(err.detail.contains("not finite"));
}
