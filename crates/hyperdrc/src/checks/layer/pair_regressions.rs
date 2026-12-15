//! Component-local evidence, native pair operations and delayed projection.

use super::coverage_regressions::{remote, strip};
use super::tests::ipc_point;
use super::*;
use crate::geometry::{empty_profile, regions_to_profile};
use crate::scalar::scalar;

/// Require one grouped finding at the requested severity, with no
/// per-aperture index. Compare the individual rectangular areas.
fn grouped(hits: &[Violation], check: &str, severity: Severity, expected: &[f64]) {
    assert_eq!(hits.len(), 1, "{hits:?}");
    let hit = &hits[0];
    assert_eq!(hit.check, check, "{hits:?}");
    assert_eq!(hit.severity, severity);
    assert_eq!(hit.layers, ["A", "B"]);
    assert_eq!(hit.island_index, None);
    let mut areas = hit.polygons.iter().map(|p| p.area).collect::<Vec<_>>();
    areas.sort_by(f64::total_cmp);
    assert_eq!(areas, expected);
}

/// Adjacent strips meet left of the grid origin. A radius-half disk
/// centered anywhere in the marker crosses that seam. Neither strip
/// alone can support it, even though the marker lies in the right one.
#[test]
fn erosion_needs_blockers_outside_the_legend_bounds() {
    let blockers = regions_to_profile(&[&strip(-1.25, 2.), &strip(0.75, 2.)], None).unwrap();
    let legend = polygon_to_profile(rect_polygon([0.125, 0.], [0.125, 0.5], 0.), None);
    let hits = silkscreen_clearance("A", &legend, "B", &blockers, &scalar("-0.5"), &0.into());
    grouped(&hits, "silkscreen-clearance", Severity::Warning, &[0.0625]);
}

/// Authored repeats name one filled set. Two touching area-four
/// strips make one component strictly above the area-seven cutoff.
#[test]
fn compare_the_regularized_subject_area() {
    let left = strip(-0.5, 1.);
    let right = strip(0.5, 1.);
    let both = regions_to_profile(&[&left, &right, &left], None).unwrap();
    let cover = strip(0., 2.);
    for (check, hits) in [
        (
            "exposed-copper",
            exposed_copper("A", &both, "B", &cover, &7.into()),
        ),
        (
            "silkscreen-overlap",
            silkscreen_overlap("A", &both, "B", &cover, &7.into()),
        ),
        (
            "silkscreen-clearance",
            silkscreen_clearance("A", &both, "B", &cover, &0.into(), &7.into()),
        ),
    ] {
        grouped(&hits, check, Severity::Warning, &[8.]);
    }
    assert!(exposed_copper("A", &both, "B", &cover, &8.into()).is_empty());
}

/// The ring is outside all openings. Count covered copper only once.
#[test]
fn repeated_copper_does_not_double_mask_risk() {
    let pad = strip(0., 1.);
    let both = regions_to_profile(&[&pad, &pad], None).unwrap();
    let opening = strip(1., 1.);
    let hits = solder_mask_overlap_clearance("A", &both, "B", &opening, &scalar("0.25"), &0.into());
    grouped(
        &hits,
        "solder-mask-overlap-clearance",
        Severity::Warning,
        &[1.],
    );
}

/// An unprojectable blocker is no closer than the native operation says.
#[test]
fn distant_disk_is_clear_without_any_finite_marker() {
    let pad = strip(0., 1.);
    let disk = remote();
    for hits in [
        exposed_copper("A", &pad, "B", &disk, &0.into()),
        silkscreen_overlap("A", &disk, "B", &pad, &0.into()),
        silkscreen_clearance("A", &pad, "B", &disk, &1.into(), &0.into()),
        solder_mask_overlap_clearance("A", &pad, "B", &disk, &1.into(), &0.into()),
    ] {
        assert!(hits.is_empty(), "{hits:?}");
    }
}

/// Two reportable strips separated from a native disk of area π.
fn separated() -> PcbRegion {
    regions_to_profile(&[&strip(-3., 1.), &remote(), &strip(3., 2.)], None).unwrap()
}

/// A disk at 1e400 has a well-defined overlap below the area cutoff.
#[test]
fn copper_overlap_filters_native_area_first() {
    let all = separated();
    let hits = copper_overlap("A", &all, "B", &all, &scalar("3.5"));
    grouped(&hits, "copper-overlap", Severity::Error, &[4., 8.]);
}

/// A required but unrepresentable marker cannot suppress other overlaps.
#[test]
fn reportable_overlaps_survive_projection_failure() {
    let all = separated();
    for (check, severity, hits) in [
        (
            "copper-overlap",
            Severity::Error,
            copper_overlap("A", &all, "B", &all, &0.into()),
        ),
        (
            "exposed-copper",
            Severity::Warning,
            exposed_copper("A", &all, "B", &all, &0.into()),
        ),
        (
            "silkscreen-overlap",
            Severity::Warning,
            silkscreen_overlap("A", &all, "B", &all, &0.into()),
        ),
    ] {
        assert_eq!(hits.len(), 2, "{hits:?}");
        assert_eq!(hits[0].check, "geometry-uncertainty");
        assert_eq!(hits[0].layers, ["A", "B"]);
        grouped(&hits[1..], check, severity, &[4., 8.]);
    }
}

/// An empty outline leaves all three components outside. Only two
/// exceed 3.5, and both have finite coordinates.
#[test]
fn edge_checks_measure_before_projection() {
    let all = separated();
    let empty = empty_profile(None);
    let limit = scalar("3.5");
    for (check, severity, hits) in [
        (
            "copper-to-board-edge-clearance",
            Severity::Error,
            board_edge_clearance("A", &all, "B", &empty, &0.into(), &limit),
        ),
        (
            "silkscreen-to-board-edge-clearance",
            Severity::Warning,
            silkscreen_board_edge_clearance("A", &all, "B", &empty, &0.into(), &limit),
        ),
        (
            "solder-mask-to-board-edge-clearance",
            Severity::Warning,
            solder_mask_board_edge_clearance("A", &all, "B", &empty, &0.into(), &limit),
        ),
    ] {
        grouped(&hits, check, severity, &[4., 8.]);
    }
}

/// A net on one island says nothing about a disconnected overlap.
#[test]
fn ipc_evidence_stays_on_its_component() {
    let all = regions_to_profile(&[&strip(-3., 1.), &strip(3., 2.)], None).unwrap();
    let points = [
        ipc_point(" GND ", [-3., 0.]),
        ipc_point("GND", [-3., 1.]),
        ipc_point("edge", [2., 0.]),
        ipc_point("  ", [3., 0.]),
    ];
    let hits = copper_overlap_with_ipc356("A", &all, "B", &all, &points, &0.into());
    assert_eq!(hits.len(), 2, "{hits:?}");
    for (severity, area, message) in [
        (Severity::Warning, 4., "same-net evidence for GND"),
        (Severity::Error, 8., "without IPC-D-356"),
    ] {
        let hit = hits.iter().find(|h| h.severity == severity).unwrap();
        grouped(
            std::slice::from_ref(hit),
            "copper-overlap",
            severity,
            &[area],
        );
        assert!(hit.message.as_deref().unwrap().contains(message));
    }
}

/// The area-four component is excluded at equality. Its net cannot
/// lower the severity of the area-eight component.
#[test]
fn filtered_ipc_evidence_cannot_downgrade_a_finding() {
    let all = regions_to_profile(&[&strip(-3., 1.), &strip(3., 2.)], None).unwrap();
    let hits = copper_overlap_with_ipc356(
        "A",
        &all,
        "B",
        &all,
        &[ipc_point("GND", [-3., 0.])],
        &4.into(),
    );
    grouped(&hits, "copper-overlap", Severity::Error, &[8.]);
}

/// Distinct nets on distinct islands each warrant their own warning.
/// Equal sets share one report and retain both qualifying shapes.
#[test]
fn group_only_identical_net_sets() {
    let all = regions_to_profile(&[&strip(-3., 1.), &strip(0., 1.), &strip(3., 2.)], None).unwrap();
    let points = [
        ipc_point("VCC", [3., 0.]),
        ipc_point("GND", [0., 0.]),
        ipc_point("GND", [-3., 0.]),
    ];
    let hits = copper_overlap_with_ipc356("A", &all, "B", &all, &points, &0.into());
    assert_eq!(hits.len(), 2, "{hits:?}");
    grouped(&hits[..1], "copper-overlap", Severity::Warning, &[4., 4.]);
    grouped(&hits[1..], "copper-overlap", Severity::Warning, &[8.]);
    for (v, name) in hits.iter().zip(["GND", "VCC"]) {
        assert!(v.message.as_deref().unwrap().contains(name));
    }
}

/// Both a hole and its boundary are outside the evidence domain.
/// The outer four-unit square minus its central unit square has area 15.
#[test]
fn ipc_ignores_holes_and_their_boundaries() {
    let pad = strip(0., 4.);
    let hole = polygon_to_profile(rect_polygon([0., 0.], [1., 1.], 0.), None);
    let frame = difference_for_check(&pad, &hole, "test", Vec::new()).unwrap();
    let points = [
        ipc_point("A", [0., 0.]),
        ipc_point("B", [0.5, 0.]),
        ipc_point("C", [1., 0.]),
    ];
    let hits = copper_overlap_with_ipc356("A", &pad, "B", &frame, &points, &0.into());
    grouped(&hits, "copper-overlap", Severity::Warning, &[15.]);
    assert!(hits[0].message.as_deref().unwrap().contains("for C;"));
    assert_eq!(hits[0].polygons[0].holes.len(), 1);
}

/// A point at an unresolved left edge blocks its own overlap alone.
#[test]
fn unresolved_ipc_membership_is_local() {
    let all = regions_to_profile(&[&strip(1., 2.), &strip(5., 1.)], None).unwrap();
    let mut p = ipc_point("GND", [0., 0.]);
    p.location[0] = crate::test_support::terminal_zero(Scalar::zero());
    let hits = copper_overlap_with_ipc356("A", &all, "B", &all, &[p], &0.into());
    assert_eq!(hits.len(), 2, "{hits:?}");
    assert_eq!(hits[0].check, "geometry-uncertainty");
    assert_eq!(hits[0].layers, ["A", "B"]);
    grouped(&hits[1..], "copper-overlap", Severity::Error, &[4.]);
}

/// Outward allowance may cover an exterior strip. Inward allowance
/// leaves a frame with one hole, and its area threshold is strict.
#[test]
fn board_margins_are_signed() {
    let board = strip(0., 4.);
    let pad = polygon_to_profile(rect_polygon([2.125, 0.], [0.25, 1.], 0.), None);
    assert!(board_edge_clearance("A", &pad, "B", &board, &scalar("-0.25"), &0.into()).is_empty());
    let run = |area: i32| {
        silkscreen_board_edge_clearance("A", &board, "B", &board, &scalar("0.5"), &area.into())
    };
    let hits = run(6);
    grouped(
        &hits,
        "silkscreen-to-board-edge-clearance",
        Severity::Warning,
        &[7.],
    );
    assert_eq!(hits[0].polygons[0].holes.len(), 1);
    assert!(run(7).is_empty());
}

/// A neighboring opening covers the copper even where the first
/// opening's expansion reaches it. A nonpositive band has no material.
#[test]
fn remove_the_whole_opening_union() {
    let pad = strip(1., 1.);
    let mask = regions_to_profile(&[&strip(0., 1.), &pad], None).unwrap();
    for distance in [-1, 0, 1] {
        let hits =
            solder_mask_overlap_clearance("A", &pad, "B", &mask, &distance.into(), &(-1).into());
        assert!(hits.is_empty(), "{hits:?}");
    }
}

/// Exercise all public paths with the same area gate and signed width.
fn reviews(a: &PcbRegion, b: &PcbRegion, d: &Scalar) -> [Vec<Violation>; 9] {
    let z = Scalar::zero();
    [
        copper_overlap("A", a, "B", b, &z),
        copper_overlap_with_ipc356("A", a, "B", b, &[ipc_point("N", [0., 0.])], &z),
        exposed_copper("A", a, "B", b, &z),
        silkscreen_overlap("A", a, "B", b, &z),
        silkscreen_clearance("A", a, "B", b, d, &z),
        solder_mask_overlap_clearance("A", a, "B", b, d, &z),
        board_edge_clearance("A", a, "B", b, d, &z),
        silkscreen_board_edge_clearance("A", a, "B", b, d, &z),
        solder_mask_board_edge_clearance("A", a, "B", b, d, &z),
    ]
}

/// Neither an empty operand nor a zero-width band hides an invalid source.
#[test]
fn validate_both_layers_before_empty_shortcuts() {
    let empty = empty_profile(None);
    let failed = empty
        .clone()
        .with_exact_construction_error("missing profile");
    for (a, b) in [(&empty, &failed), (&failed, &empty)] {
        for hits in reviews(a, b, &0.into()) {
            assert_eq!(hits.len(), 1, "{hits:?}");
            assert_eq!(hits[0].check, "geometry-uncertainty");
            assert_eq!(hits[0].layers, ["A", "B"]);
            assert!(
                hits[0]
                    .message
                    .as_deref()
                    .unwrap()
                    .contains("missing profile")
            );
        }
    }
}

/// Warm caches and an empty margin still obey shared work denial.
/// Retry must restore the full report including identifiers.
#[test]
fn paired_reviews_obey_shared_denial_and_retry() {
    let land = strip(0., 1.);
    let run = || reviews(&land, &land, &0.into());
    let expected = run();
    assert!(
        expected[..5]
            .iter()
            .all(|h| h.len() == 1 && h[0].check != "geometry-uncertainty")
    );
    assert!(expected[5..].iter().all(Vec::is_empty));
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for hits in run() {
                assert_eq!(hits.len(), 1, "{hits:?}");
                assert_eq!(hits[0].check, "geometry-uncertainty");
                assert_eq!(hits[0].layers, ["A", "B"]);
            }
        },
    );
    assert!(denied.result.is_err());
    assert_eq!(
        serde_json::to_value(run()).unwrap(),
        serde_json::to_value(expected).unwrap()
    );
}

/// A decoded leading space can distinguish two authored net names.
/// Formatting them for display cannot turn mixed evidence into a warning.
#[test]
fn ipc_decoded_names_do_not_collapse_on_overlap() {
    let region = strip(0., 1.);
    let points = crate::ipc356::parse_ipc356("327 /A X0Y0\n327 /HYPERHEX_2041 X0Y0\n");
    let points = crate::ipc356::overlap_points(&points);
    let hits = copper_overlap_with_ipc356("A", &region, "B", &region, &points, &0.into());
    grouped(&hits, "copper-overlap", Severity::Error, &[4.]);
    assert!(
        hits[0]
            .message
            .as_deref()
            .unwrap()
            .contains("HYPERHEX_2041")
    );
}
