//! Exercise native outline containment, cutout ownership and reporting.

use super::tests::{region, square};
use super::*;
use crate::checks::union_for_check;
use crate::geometry::{circle_region, empty_profile, rectangle_region, regions_to_profile};
use crate::scalar::scalar;

/// Build concentric, independently authored contours in the supplied order.
fn contours(radii: &[i32]) -> PcbRegion {
    region(
        "edge",
        radii
            .iter()
            .map(|r| {
                let r = f64::from(*r);
                square(-r, -r, r, r)
            })
            .collect(),
    )
}

/// Review subject material against a closed zero-clearance band.
fn hits(outline: &PcbRegion, subject: &PcbRegion) -> Vec<Violation> {
    board_outline_cutout_clearance("top", subject, "edge", outline, &0.into(), &0.into())
}

/// Require one ordinary cutout warning with the expected native material area.
fn intrusion(hits: &[Violation], area: f64) {
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert_eq!(hits[0].check(), "board-outline-cutout-clearance");
    assert_eq!(hits[0].severity(), Severity::Warning);
    assert_eq!(hits[0].layers(), ["top", "edge"]);
    assert_eq!(hits[0].total_area(), area);
}

/// Keep one blocking refusal attributed to the reviewed pair.
fn refused(hits: &[Violation]) {
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert_eq!(hits[0].check(), "geometry-uncertainty");
    assert_eq!(hits[0].layers(), ["top", "edge"]);
}

/// One authored polygon can already own a cutout, without another exterior.
#[test]
fn retained_hole_supplies_a_cutout() {
    let outline = region(
        "edge",
        vec![Polygon::new(
            square(-4., -4., 4., 4.).exterior().clone(),
            vec![square(-2., -2., 2., 2.).exterior().clone()],
        )],
    );
    intrusion(&hits(&outline, &contours(&[1])), 4.);
    let nested = board_outline_nesting_readiness("edge", &outline);
    assert_eq!(nested.len(), 1);
    assert_eq!(nested[0].locations(), [[0., 0.]]);
}

/// A difference result owns the same hole before and after warming its
/// finite projection. Interior tangency and an exact exterior gap differ.
#[test]
fn generated_hole_has_a_closed_band() {
    let outline =
        difference_for_check(&contours(&[6]), &contours(&[3]), "fixture", vec![]).unwrap();
    for warm in [false, true] {
        if warm {
            assert_eq!(
                outline.try_to_multipolygon().unwrap().0[0]
                    .interiors()
                    .len(),
                1
            );
        }
        for (x, expected) in [("4.5", true), ("4.5000000000000001", false)] {
            let subject = PcbRegion::new(
                rectangle_region(&[scalar(x), 0.into()], &[1.into(), 1.into()], &0.into()).unwrap(),
                None,
            );
            let found = board_outline_cutout_clearance(
                "top",
                &subject,
                "edge",
                &outline,
                &1.into(),
                &0.into(),
            );
            if expected {
                intrusion(&found, 0.);
                assert!(found[0].polygons().is_empty());
            } else {
                assert!(found.is_empty(), "{found:?}");
            }
        }
    }
}

/// Copper at radius greater than the inscribed display diamond still
/// lies inside the exact circular cutout.
#[test]
fn generated_round_cutout_uses_the_arc() {
    let disk = PcbRegion::new(
        circle_region(&[0.into(), 0.into()], &2.into()).unwrap(),
        None,
    );
    let outline = difference_for_check(&contours(&[5]), &disk, "fixture", vec![]).unwrap();
    let inside = region("top", vec![square(1.125, 1.125, 1.25, 1.25)]);
    intrusion(&hits(&outline, &inside), 1. / 64.);
    let outside = region("top", vec![square(1.5, 1.5, 1.75, 1.75)]);
    assert!(hits(&outline, &outside).is_empty());
}

/// The immediate island stays material. The hole inside it is a
/// distinct cutout even though every bounding box has the same center.
#[test]
fn concentric_windows_are_distinct_and_exclude_islands() {
    for radii in [[6, 4, 2, 1], [1, 2, 6, 4], [2, 4, 1, 6]] {
        let outline = contours(&radii);
        let found = hits(&outline, &contours(&[5]));
        assert_eq!(found.len(), 2, "{found:?}");
        let frame = found.iter().find(|v| v.total_area() == 48.).unwrap();
        assert_eq!(frame.polygons().len(), 1);
        assert_eq!(frame.polygons()[0].holes.len(), 1);
        let inner = found.iter().find(|v| v.total_area() == 4.).unwrap();
        assert!(inner.polygons()[0].holes.is_empty());
        let island = region("top", vec![square(1.25, 0., 1.75, 0.5)]);
        assert!(hits(&outline, &island).is_empty());
        let nested = board_outline_nesting_readiness("edge", &outline);
        assert_eq!(nested.len(), 1);
        assert_eq!(nested[0].locations(), [[0., 0.]; 3]);
    }
}

/// A native island inside a hole belongs to the board. Expanding
/// the window reaches the island from its outer edge.
#[test]
fn generated_island_is_protected_until_clearance_reaches_it() {
    let ring = difference_for_check(&contours(&[6]), &contours(&[4]), "fixture", vec![]).unwrap();
    let outline = union_for_check(&ring, &contours(&[2]), "fixture", vec![]).unwrap();
    let subject = contours(&[1]);
    assert!(hits(&outline, &subject).is_empty());
    intrusion(&hits(&outline, &contours(&[5])), 48.);
    intrusion(
        &board_outline_cutout_clearance("top", &subject, "edge", &outline, &1.into(), &0.into()),
        0.,
    );
}

/// The old ratio admitted a partly exterior contour. Any positive
/// overhang refutes full containment, even below the ratio's threshold.
#[test]
fn a_small_exterior_sliver_is_not_nested() {
    for end in [10.000001, 10. + 2f64.powi(-48)] {
        let edge = region(
            "edge",
            vec![square(0., 0., 10., 10.), square(7., 2., end, 5.)],
        );
        assert!(board_outline_nesting_readiness("edge", &edge).is_empty());
        assert!(hits(&edge, &region("top", vec![square(8., 3., 9., 4.)])).is_empty());
    }
}

/// Exact congruence collapses repeated cuts. The duplicate review
/// tolerance cannot collapse a smaller enclosed fill to its enclosing box.
#[test]
fn near_equal_native_contours_still_enclose_a_cutout() {
    let size = scalar("9.99999999999999999");
    let inner = PcbRegion::new(
        rectangle_region(&[0.into(), 0.into()], &[size.clone(), size], &0.into()).unwrap(),
        None,
    );
    let outer = contours(&[5]);
    let outline = regions_to_profile(&[&outer, &inner, &inner, &outer], None).unwrap();
    intrusion(&hits(&outline, &contours(&[1])), 4.);
    let nested = board_outline_nesting_readiness("edge", &outline);
    assert_eq!(nested.len(), 1);
    assert_eq!(nested[0].locations(), [[0., 0.]]);
}

/// Test the exact contour against a concave parent with a narrow
/// exterior slot inside its bounds. Box containment is insufficient.
#[test]
fn narrow_reentrant_slot_defeats_area_and_corner_tests() {
    let outer = crate::geometry::polygon_from_points(vec![
        [0., 0.],
        [10., 0.],
        [10., 10.],
        [5.000001, 10.],
        [5.000001, 4.],
        [5., 4.],
        [5., 10.],
        [0., 10.],
    ]);
    let outline = region("edge", vec![outer, square(2., 2., 8., 8.)]);
    assert!(hits(&outline, &region("top", vec![square(3., 3., 4., 4.)])).is_empty());
    assert!(board_outline_nesting_readiness("edge", &outline).is_empty());
}

/// Disjoint native components beyond the projection range cannot
/// force an error when the query needs no marker for them.
#[test]
fn remote_exterior_does_not_need_a_report() {
    let local = contours(&[5, 3]);
    let outline =
        regions_to_profile(&[&local, &super::coverage_regressions::remote()], None).unwrap();
    intrusion(&hits(&outline, &contours(&[1])), 4.);
    let nested = board_outline_nesting_readiness("edge", &outline);
    assert_eq!(nested.len(), 1);
    assert_eq!(nested[0].check(), "board-outline-nesting-readiness");
    assert_eq!(nested[0].locations(), [[0., 0.]]);
}

/// Validate both inputs before taking an empty shortcut.
#[test]
fn validate_sources_before_shortcuts() {
    let bad = empty_profile(None).with_exact_construction_error("failed subject");
    refused(&hits(&empty_profile(None), &bad));
    refused(&hits(&bad, &empty_profile(None)));
}

/// An unknown clearance direction cannot be treated as zero even in preview.
#[test]
fn unresolved_direction_blocks_a_window() {
    let outline = contours(&[4, 2]);
    let unknown = crate::test_support::terminal_zero(0.into());
    let run = || {
        board_outline_cutout_clearance(
            "top",
            &contours(&[1]),
            "edge",
            &outline,
            &unknown,
            &0.into(),
        )
    };
    refused(&run());
    let result = hypercurve::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, run);
    refused(&result.certified().unwrap());
}

/// Exact comparisons distinguish contact, unexpanded intrusion and
/// strictly above-threshold material. Negative clearance skips contact.
#[test]
fn signed_band_and_exact_area_gate() {
    let outline = contours(&[4, 2]);
    let inside = contours(&[1]);
    let tangent = region("top", vec![square(2., 0., 3., 1.)]);
    let run = |subject, distance: i32, area: i32| {
        board_outline_cutout_clearance(
            "top",
            subject,
            "edge",
            &outline,
            &distance.into(),
            &area.into(),
        )
    };
    intrusion(&run(&inside, -1, 3), 4.);
    assert!(run(&inside, -1, 4).is_empty());
    assert!(run(&inside, 0, 4).is_empty());
    assert!(run(&tangent, -1, 0).is_empty());
    intrusion(&run(&tangent, 0, 0), 0.);
    intrusion(&run(&tangent, 1, 0), 1.);
}

/// Two distinct boundaries touch the same strip and need distinct
/// identities even when neither intersection supplies a polygon.
#[test]
fn contacts_identify_their_own_windows() {
    let outline = region(
        "edge",
        vec![
            square(-5., -5., 5., 5.),
            square(-3., -1., -1., 1.),
            square(1., -1., 3., 1.),
        ],
    );
    let found = hits(&outline, &contours(&[1]));
    assert_eq!(found.len(), 2);
    for v in &found {
        intrusion(std::slice::from_ref(v), 0.);
        assert!(v.polygons().is_empty());
    }
    assert_eq!(found[0].island_index(), Some(1));
    assert_eq!(found[1].island_index(), Some(2));
    assert_ne!(found[0].id(), found[1].id());
    assert_ne!(found[0].evidence_id(), found[1].evidence_id());
}

/// Two intersecting exteriors contain one smaller contour. Either
/// could own the cutout, so a parity count cannot establish material.
#[test]
fn incomparable_parents_refuse_the_cutout() {
    let edge = region(
        "edge",
        vec![
            square(-4., -4., 2., 4.),
            square(-2., -4., 4., 4.),
            square(-1., -1., 1., 1.),
        ],
    );
    refused(&hits(&edge, &contours(&[1])));
    let nested = board_outline_nesting_readiness("edge", &edge);
    assert_eq!(nested.len(), 1);
    assert_eq!(nested[0].locations(), [[0., 0.]]);
}

/// Required remote marker failure leaves a local marker reportable.
#[test]
fn missing_remote_marker_preserves_local_warning() {
    let outer = PcbRegion::new(
        circle_region(&[scalar("1e400"), 0.into()], &3.into()).unwrap(),
        None,
    );
    let edge = regions_to_profile(
        &[
            &contours(&[5, 3]),
            &outer,
            &super::coverage_regressions::remote(),
        ],
        None,
    )
    .unwrap();
    let nested = board_outline_nesting_readiness("edge", &edge);
    assert_eq!(nested.len(), 2, "{nested:?}");
    assert!(nested.iter().any(|v| v.check() == "geometry-uncertainty"));
    let local = nested
        .iter()
        .find(|v| v.check() == "board-outline-nesting-readiness")
        .unwrap();
    assert_eq!(local.locations(), [[0., 0.]]);
}

/// A warmed outline cannot publish clear or partial results after
/// shared work denial. A fresh unrestricted review can retry.
#[test]
fn warmed_cutouts_obey_shared_budget() {
    let edge = contours(&[5, 3]);
    let subject = contours(&[1]);
    intrusion(&hits(&edge, &subject), 4.);
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            refused(&hits(&edge, &subject));
            let nested = board_outline_nesting_readiness("edge", &edge);
            assert_eq!(nested.len(), 1);
            assert_eq!(nested[0].check(), "geometry-uncertainty");
        },
    );
    assert!(denied.result.is_err());
    intrusion(&hits(&edge, &subject), 4.);
}

/// An optional display marker must neither decide nor erase a
/// certified duplicate contour finding.
#[test]
fn duplicate_review_projects_only_available_markers() {
    let remote = super::coverage_regressions::remote();
    let local = contours(&[2, 2]);
    for (sources, expected) in [
        (vec![&remote, &remote], vec![]),
        (vec![&local, &remote], vec![[0., 0.]]),
    ] {
        let edge = regions_to_profile(&sources, None).unwrap();
        let found = board_outline_duplicate_readiness("edge", &edge);
        assert_eq!(found.len(), 1);
        assert_eq!(
            found[0].check(),
            "board-outline-duplicate-readiness",
            "{found:?}"
        );
        assert_eq!(found[0].severity(), Severity::Warning);
        assert_eq!(found[0].locations(), expected);
    }
}

/// A child may precede both copies of its parent. A shared edge
/// does not remove the child's strict subset relation.
#[test]
fn repeated_later_parent_counts_once() {
    let outer = square(0., 0., 8., 8.);
    let edge = region("edge", vec![square(0., 1., 3., 4.), outer.clone(), outer]);
    let top = region("top", vec![square(1., 2., 2., 3.)]);
    intrusion(&hits(&edge, &top), 1.);
    let nested = board_outline_nesting_readiness("edge", &edge);
    assert_eq!(nested.len(), 1);
    assert_eq!(nested[0].locations(), [[1.5, 2.5]]);
}

/// Equal area, center and exterior do not prove duplication. Each
/// profile covers the hole of the other and misses its own.
#[test]
fn different_hole_positions_disprove_duplication() {
    let profiles = [-2., 1.].map(|x| {
        Polygon::new(
            square(-4., -4., 4., 4.).exterior().clone(),
            vec![square(x, 0., x + 1., 1.).exterior().clone()],
        )
    });
    let edge = region("edge", profiles.into());
    assert!(board_outline_duplicate_readiness("edge", &edge).is_empty());
}

/// Overlapping clearance bands can each cover the whole subject.
/// The same clipped polygon belongs to two separate window reviews.
#[test]
fn shared_intrusion_polygon_keeps_both_identities() {
    let edge = region(
        "edge",
        vec![
            square(-5., -5., 5., 5.),
            square(-3., -1., -1., 1.),
            square(1., -1., 3., 1.),
        ],
    );
    let top = region("top", vec![square(-0.5, -0.5, 0.5, 0.5)]);
    let found = board_outline_cutout_clearance("top", &top, "edge", &edge, &2.into(), &0.into());
    assert_eq!(found.len(), 2);
    for v in &found {
        intrusion(std::slice::from_ref(v), 1.);
        assert_eq!(v.polygons().len(), 1);
    }
    assert_ne!(found[0].id(), found[1].id());
    assert_ne!(found[0].evidence_id(), found[1].evidence_id());
}
