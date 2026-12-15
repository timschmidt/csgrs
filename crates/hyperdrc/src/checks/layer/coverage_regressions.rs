//! Signed copper margins and native material differences at the report boundary.

use super::*;
use crate::geometry::{circle_region, empty_profile, regions_to_profile};
use crate::scalar::scalar;

/// A centered strip of height four, with exactly representable edges.
pub(super) fn strip(x: f64, width: f64) -> PcbRegion {
    polygon_to_profile(rect_polygon([x, 0.], [width, 4.], 0.), None)
}

/// Two adjacent lands fill a four-unit square. A half-unit erosion leaves
/// the central three-unit square intact across their shared edge.
#[test]
fn erode_the_copper_union() {
    let left = strip(-1., 2.);
    let right = strip(1., 2.);
    let features = [&left, &right];
    let copper = strip(0., 4.);
    let aperture = polygon_to_profile(rect_polygon([0., 0.], [0.5, 1.], 0.), None);
    let margin = scalar("-0.5");
    for hits in [
        paste_overhang("P", &aperture, "C", &copper, &margin, &0.into()),
        solder_mask_expansion("C", &copper, "M", &aperture, &margin, &0.into()),
        paste_overhang_from_features("P", &aperture, "C", &copper, &features, &margin, &0.into()),
        solder_mask_expansion_from_features(
            "C",
            &copper,
            &features,
            "M",
            &aperture,
            &margin,
            &0.into(),
        ),
    ] {
        assert!(hits.is_empty(), "{hits:?}");
    }
}

/// Unknown direction cannot silently select the unexpanded land.
#[test]
fn unresolved_feature_margin() {
    let land = strip(0., 2.);
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    let unknown =
        crate::test_support::terminal_zero(&sine * &sine + &cosine * &cosine - Scalar::one());
    let hits = paste_overhang_from_features("P", &land, "C", &land, &[&land], &unknown, &0.into());
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert_eq!(hits[0].check, "geometry-uncertainty");
    assert_eq!(hits[0].layers, ["P", "C"]);
}

/// A unit disk beyond the report coordinate range still has native area π.
pub(super) fn remote() -> PcbRegion {
    PcbRegion::new(
        circle_region(&[scalar("1e400"), Scalar::zero()], &Scalar::one()).unwrap(),
        None,
    )
}

/// A complete native cover removes all material without a report view.
#[test]
fn native_coverage_without_projection() {
    let disk = remote();
    for hits in [
        paste_aperture_coverage("P", &disk, "C", &disk, &0.into()),
        paste_mask_alignment("P", &disk, "M", &disk, &0.into()),
        solder_mask_opening_coverage("C", &disk, "M", &disk, &0.into()),
    ] {
        assert!(hits.is_empty(), "{hits:?}");
    }
}

/// Repeated copper outlines contribute once. A remote disk below the
/// threshold requires no report even though its bounds cannot be indexed.
#[test]
fn filter_by_material_before_projection() {
    let land = strip(0., 1.);
    let all = regions_to_profile(&[&land, &land, &remote()], None).unwrap();
    let empty = empty_profile(None);
    let hits = solder_mask_opening_coverage("C", &all, "M", &empty, &scalar("3.5"));
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert_eq!(hits[0].check, "solder-mask-opening-coverage");
    assert_eq!(hits[0].severity, Severity::Error);
    assert_eq!(hits[0].polygons.len(), 1);
    assert_eq!(hits[0].polygons[0].area, 4.);
}

/// A required failed report leaves both independent shapes in one warning.
#[test]
fn keep_independent_remainders() {
    let all = regions_to_profile(&[&strip(-3., 1.), &remote(), &strip(3., 2.)], None).unwrap();
    let hits = paste_overhang("P", &all, "C", &empty_profile(None), &0.into(), &0.into());
    assert_eq!(hits.len(), 2, "{hits:?}");
    assert_eq!(hits[0].check, "geometry-uncertainty");
    assert_eq!(hits[0].layers, ["P", "C"]);
    assert_eq!(hits[1].check, "paste-aperture-overhang");
    assert_eq!(hits[1].severity, Severity::Warning);
    let mut areas = hits[1].polygons.iter().map(|p| p.area).collect::<Vec<_>>();
    areas.sort_by(f64::total_cmp);
    assert_eq!(areas, [4., 8.]);
}

/// A warm material cache cannot publish results after denial or contaminate retry.
#[test]
fn covered_cache_obeys_shared_budget() {
    let land = strip(0., 2.);
    let run = || paste_mask_alignment("P", &land, "M", &land, &0.into());
    assert!(run().is_empty());
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            let hits = run();
            assert_eq!(hits.len(), 1);
            assert_eq!(hits[0].check, "geometry-uncertainty");
        },
    );
    assert!(denied.result.is_err());
    assert!(run().is_empty());
}

/// A half-unit erosion of the four-unit square leaves a three-unit
/// square. The report is the outer frame of area seven, with one hole.
#[test]
fn erosion_keeps_the_outer_defect_and_the_inner_hole() {
    let land = strip(0., 4.);
    let left = strip(-1., 2.);
    let right = strip(1., 2.);
    let run = |limit: i32| {
        solder_mask_expansion_from_features(
            "C",
            &land,
            &[&left, &right],
            "M",
            &land,
            &scalar("-0.5"),
            &limit.into(),
        )
    };
    let hits = run(6);
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert_eq!(hits[0].check, "solder-mask-expansion");
    assert_eq!(hits[0].layers, ["C", "M"]);
    assert_eq!(hits[0].polygons.len(), 1);
    assert_eq!(hits[0].polygons[0].area, 7.);
    assert_eq!(hits[0].polygons[0].holes.len(), 1);
    assert!(run(7).is_empty());
}

/// A cover splitting one pad yields two area-four pieces. The threshold
/// applies to each separately even though their sum exceeds it.
#[test]
fn measure_split_remainders_individually() {
    let land = strip(0., 3.);
    let paste = strip(0., 1.);
    let run = |limit: i32| paste_aperture_coverage("P", &paste, "C", &land, &limit.into());
    assert!(run(4).is_empty());
    let hits = run(3);
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert_eq!(hits[0].check, "paste-aperture-coverage");
    assert_eq!(hits[0].layers, ["P", "C"]);
    assert_eq!(hits[0].polygons.len(), 2);
    assert!(hits[0].polygons.iter().all(|p| p.area == 4.));
}

/// Validate even remote or redundant sources before an empty subject
/// or a complete first land can short-circuit the difference.
#[test]
fn validate_every_feature_even_for_empty_subjects() {
    let empty = empty_profile(None);
    let failed = empty.clone().with_exact_construction_error("missing cover");
    let land = strip(0., 4.);
    for hits in [
        paste_mask_alignment("P", &empty, "M", &failed, &0.into()),
        paste_overhang_from_features(
            "P",
            &land,
            "C",
            &land,
            &[&land, &failed],
            &0.into(),
            &0.into(),
        ),
        solder_mask_expansion_from_features(
            "C",
            &land,
            &[&land, &failed],
            "M",
            &empty,
            &scalar("-0.5"),
            &0.into(),
        ),
    ] {
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].check, "geometry-uncertainty");
        assert!(
            hits[0]
                .message
                .as_deref()
                .unwrap()
                .contains("missing cover")
        );
    }
}

/// The retained list controls coverage even if the compatibility
/// aggregate contains unrelated copper or has failed construction.
#[test]
fn retained_features_define_the_cover() {
    let land = strip(0., 2.);
    let failed = empty_profile(None).with_exact_construction_error("unused aggregate");
    let hits = paste_overhang_from_features("P", &land, "C", &land, &[], &0.into(), &0.into());
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].check, "paste-aperture-overhang");
    assert_eq!(hits[0].polygons[0].area, 8.);
    assert!(
        solder_mask_expansion_from_features(
            "C",
            &failed,
            &[&land],
            "M",
            &land,
            &0.into(),
            &0.into()
        )
        .is_empty()
    );
}
