//! Check layer-level decisions at the native area, width and report boundaries.

use super::coverage_regressions::{remote, strip};
use super::*;
use crate::geometry::{empty_profile, regions_to_profile};
use crate::scalar::scalar;

/// Require one grouped warning and return it for an independent shape check.
fn warning(rows: &[Violation]) -> &Violation {
    assert_eq!(rows.len(), 1, "{rows:?}");
    assert_eq!(rows[0].check, "layer-sanity", "{rows:?}");
    assert_eq!(rows[0].severity, Severity::Warning);
    &rows[0]
}

/// A unit disk centered at 10^400 cannot supply a display ring.
/// Its area exceeds one and its axis extents equal two exactly.
#[test]
fn excluded_features_do_not_require_a_report() {
    let disk = remote();
    assert!(disk.try_to_multipolygon().is_err());
    assert!(tiny_layer_feature_readiness("A", &disk, &1.into()).is_empty());
    assert!(skinny_layer_feature_readiness("A", &disk, &2.into(), &0.into()).is_empty());
    assert!(skinny_layer_feature_readiness("A", &disk, &3.into(), &4.into()).is_empty());
}

/// A selected finite profile retains its location and report area even
/// when another native profile on the layer has no finite report.
#[test]
fn independent_feature_gates_select_only_the_local_strip() {
    let local = strip(1., 0.25);
    for sources in [[&remote(), &local], [&local, &remote()]] {
        let mixed = regions_to_profile(&sources, None).unwrap();
        for rows in [
            tiny_layer_feature_readiness("A", &mixed, &1.into()),
            skinny_layer_feature_readiness("A", &mixed, &1.into(), &0.into()),
        ] {
            let result = warning(&rows);
            assert_eq!(result.layers, ["A"]);
            assert_eq!(result.locations, [[1., 0.]]);
            assert_eq!(result.total_area, 1.);
        }
    }
}

/// An eligible but unrepresentable shape blocks certification without
/// suppressing other independently reportable profiles.
#[test]
fn required_projection_failure_keeps_the_other_shape() {
    let mixed = regions_to_profile(&[&remote(), &strip(1., 0.25)], None).unwrap();
    for rows in [
        tiny_layer_feature_readiness("A", &mixed, &4.into()),
        skinny_layer_feature_readiness("A", &mixed, &3.into(), &0.into()),
    ] {
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert_eq!(rows[0].layers, ["A"]);
        let local = warning(&rows[1..]);
        assert_eq!(local.locations, [[1., 0.]]);
        assert_eq!(local.total_area, 1.);
    }
}

/// A failed source cannot be accepted merely because a numeric gate
/// disables the rule. Valid sources with disabled limits remain clear.
#[test]
fn disabled_feature_rules_validate_the_owner() {
    let bad = empty_profile(None).with_exact_construction_error("failed source");
    for rows in [
        tiny_layer_feature_readiness("A", &bad, &0.into()),
        skinny_layer_feature_readiness("A", &bad, &(-1).into(), &0.into()),
    ] {
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "geometry-uncertainty");
        assert!(
            rows[0]
                .message
                .as_deref()
                .unwrap()
                .contains("failed source")
        );
    }
}

/// Report duplicate generated profiles even without a display anchor.
/// Profiles outside the strict area gate are never compared.
#[test]
fn duplicate_islands_need_no_display() {
    let disk = remote();
    let layer = regions_to_profile(&[&disk, &disk], None).unwrap();
    let rows = duplicate_layer_island_readiness("A", &layer, &3.into());
    assert!(warning(&rows).locations.is_empty());
    assert!(duplicate_layer_island_readiness("A", &layer, &4.into()).is_empty());
    let local = strip(0., 1.);
    let layer = regions_to_profile(&[&disk, &local, &local], None).unwrap();
    let rows = duplicate_layer_island_readiness("A", &layer, &0.into());
    assert_eq!(warning(&rows).locations, [[0., 0.]]);
}

/// Compare whole layer fills in lexical order. A remote, different
/// layer never needs display geometry even if it passes the area gate.
#[test]
fn a_remote_layer_cannot_hide_a_duplicate_pair() {
    let disk = remote();
    let local = strip(0., 1.);
    let layers = [
        ("Z".into(), &local),
        ("A".into(), &disk),
        ("B".into(), &local),
    ];
    for limit in [0, 4] {
        let rows = duplicate_layer_geometry_readiness(&layers, &limit.into());
        if limit == 4 {
            assert!(rows.is_empty());
        } else {
            let pair = warning(&rows);
            assert_eq!(pair.layers, ["B", "Z"]);
            assert_eq!(pair.total_area, 4.);
        }
    }
}

/// A source failure prevents its own pairs. Other layers must still
/// be compared, and input permutations must preserve complete diagnostics.
#[test]
fn a_failed_source_leaves_valid_pairs() {
    let bad = empty_profile(None).with_exact_construction_error("bad file");
    let local = strip(0., 1.);
    let mut layers = [
        ("Z".into(), &local),
        ("A".into(), &bad),
        ("B".into(), &local),
    ];
    let run =
        |layers: &[(String, &PcbRegion)]| duplicate_layer_geometry_readiness(layers, &0.into());
    let rows = run(&layers);
    assert_eq!(rows.len(), 2, "{rows:?}");
    assert_eq!(rows[0].check, "geometry-uncertainty");
    assert_eq!(rows[0].layers, ["A", "B", "Z"]);
    assert!(rows[0].message.as_deref().unwrap().contains("bad file"));
    assert_eq!(warning(&rows[1..]).layers, ["B", "Z"]);
    layers.reverse();
    assert_eq!(
        serde_json::to_vec(&rows).unwrap(),
        serde_json::to_vec(&run(&layers)).unwrap()
    );
}

/// One reportable intersection and one excluded component belong
/// to the same duplicate layer pair. The native filter must run first.
#[test]
fn excluded_intersection_component_does_not_need_a_marker_or_shape() {
    let layer = regions_to_profile(&[&remote(), &strip(1., 2.)], None).unwrap();
    let rows = duplicate_layer_geometry_readiness(
        &[("B".into(), &layer), ("A".into(), &layer)],
        &4.into(),
    );
    let pair = warning(&rows);
    assert_eq!(pair.locations, [[1., 0.]]);
    assert_eq!(pair.polygons.len(), 1);
    assert_eq!(pair.total_area, 8.);
}

/// A required output failure on one pair leaves the second pair intact.
#[test]
fn failed_intersection_report_is_pair_local() {
    let disk = remote();
    let local = strip(1., 2.);
    let layers = [
        ("B".into(), &disk),
        ("D".into(), &local),
        ("A".into(), &disk),
        ("C".into(), &local),
    ];
    let rows = duplicate_layer_geometry_readiness(&layers, &0.into());
    assert!(
        rows.iter()
            .any(|r| r.check == "geometry-uncertainty" && r.layers == ["A", "B"]),
        "{rows:?}"
    );
    assert!(
        rows.iter()
            .any(|r| r.check == "layer-sanity" && r.layers == ["C", "D"] && r.total_area == 8.)
    );
}

/// A required upper-limit comparison cannot erase the two existing
/// warnings for an empty layer with no finite bounding box.
#[test]
fn unavailable_limit_preserves_empty_diagnostics() {
    let limit = crate::test_support::terminal_zero(0.into());
    let rows = layer_sanity("A", &empty_profile(None), Some(&limit));
    assert_eq!(rows.len(), 3, "{rows:?}");
    assert_eq!(
        rows.iter()
            .filter(|r| r.check == "geometry-uncertainty")
            .count(),
        1
    );
    for key in ["empty", "bounding"] {
        assert!(
            rows.iter()
                .any(|r| r.check == "layer-sanity" && r.message.as_deref().unwrap().contains(key))
        );
    }
}

/// Unknown feature order in a preview never becomes permission to
/// classify a threshold tie by rounding.
#[test]
fn unknown_width_does_not_certify_a_clear_layer() {
    let width = scalar("1") + crate::test_support::terminal_zero(0.into());
    let local = strip(0., 1.);
    let run = || skinny_layer_feature_readiness("A", &local, &width, &0.into());
    for rows in [
        run(),
        hypercurve::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, run)
            .certified()
            .unwrap(),
    ] {
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].check, "geometry-uncertainty");
    }
}

/// With no metadata on either rejected region, the same detail and
/// label set must still identify the two individual input failures.
#[test]
fn rejected_layers_keep_independent_evidence() {
    let bad = empty_profile(None).with_exact_construction_error("bad file");
    let mut layers = [("Z".into(), &bad), ("A".into(), &bad)];
    let rows = duplicate_layer_geometry_readiness(&layers, &0.into());
    assert_eq!(rows.len(), 2);
    assert_ne!(rows[0].id, rows[1].id);
    assert_ne!(rows[0].evidence_id, rows[1].evidence_id);
    for (row, name) in rows.iter().zip(["A", "Z"]) {
        assert_eq!(row.check, "geometry-uncertainty");
        assert_eq!(row.layers, ["A", "Z"]);
        assert_eq!(row.subjects.len(), 1);
        assert_eq!(row.subjects[0].kind, "layer");
        assert_eq!(row.subjects[0].id, name);
    }
    layers.reverse();
    assert_eq!(
        serde_json::to_vec(&rows).unwrap(),
        serde_json::to_vec(&duplicate_layer_geometry_readiness(&layers, &0.into())).unwrap()
    );
}

/// Repeated unprojectable source profiles need separate diagnostics.
/// Their source positions survive filtering an earlier ineligible strip.
#[test]
fn feature_refusals_keep_source_positions() {
    let disk = remote();
    let layer = regions_to_profile(&[&strip(0., 2.), &disk, &disk], None).unwrap();
    let rows = tiny_layer_feature_readiness("A", &layer, &4.into());
    assert_eq!(rows.len(), 2);
    assert_ne!(rows[0].id, rows[1].id);
    assert_ne!(rows[0].evidence_id, rows[1].evidence_id);
    for (i, row) in rows.iter().enumerate() {
        assert_eq!(row.check, "geometry-uncertainty");
        assert_eq!(row.subjects[0].kind, "profile");
        assert_eq!(row.subjects[0].id, (i + 1).to_string());
    }
}

/// An exact shift by a millionth of the width is admissible.
/// The next decimal exceeds the coverage limit. For width one half
/// both shifts pass the absolute box gate.
#[test]
fn whole_layer_bounds_and_coverage_are_inclusive() {
    for (width, at, beyond) in [
        ("1", "0.000001", "0.0000010000000000000001"),
        ("0.5", "0.0000005", "0.0000005000000000000001"),
    ] {
        let layer = |x| {
            PcbRegion::new(
                crate::geometry::rectangle_region(
                    &[scalar(x), 0.into()],
                    &[scalar(width), 1.into()],
                    &0.into(),
                )
                .unwrap(),
                None,
            )
        };
        for (x, pass) in [(at, true), (beyond, false)] {
            let rows = duplicate_layer_geometry_readiness(
                &[("A".into(), layer("0")), ("B".into(), layer(x))],
                &0.into(),
            );
            if pass {
                let hit = warning(&rows);
                assert_eq!(hit.polygons.len(), 1);
                assert!(
                    hit.message.as_deref().unwrap().contains("99 9999/10000%"),
                    "{hit:?}"
                );
            } else {
                assert!(rows.is_empty(), "{rows:?}");
            }
        }
    }
}

/// The smaller side can project to exactly the width limit. Equality
/// excludes a skinny finding, but a strictly smaller native side qualifies.
#[test]
fn width_and_area_ties_are_native_before_and_after_projection() {
    for (width, expected) in [
        ("0.99999999999999999", 1),
        ("1", 0),
        ("1.00000000000000001", 0),
    ] {
        let layer = PcbRegion::new(
            crate::geometry::rectangle_region(
                &[0.into(), 0.into()],
                &[scalar(width), 2.into()],
                &0.into(),
            )
            .unwrap(),
            None,
        );
        for _ in 0..2 {
            let rows = skinny_layer_feature_readiness("A", &layer, &1.into(), &0.into());
            assert_eq!(rows.len(), expected);
            if expected != 0 {
                assert_eq!(warning(&rows).total_area, 2.);
            }
            assert!(
                skinny_layer_feature_readiness(
                    "A",
                    &layer,
                    &2.into(),
                    &(scalar(width) * Scalar::from(2))
                )
                .is_empty()
            );
            assert_eq!(layer.try_to_multipolygon().unwrap().0.len(), 1);
        }
    }
}

/// Preserve all repeated source profiles while limiting optional anchors
/// to the first eight. A whole layer uses regularized material area.
#[test]
fn repeated_sources_have_individual_shapes_and_one_filled_area() {
    let layer = polygons_to_profile(vec![rect_polygon([2., 3.], [1., 1.], 0.); 10], None);
    let rows = tiny_layer_feature_readiness("A", &layer, &1.into());
    let selected = warning(&rows);
    assert_eq!(selected.polygons.len(), 10);
    assert_eq!(selected.locations, [[2., 3.]; 8]);
    assert!(layer_sanity("A", &layer, Some(&1.into())).is_empty());
    let rows = duplicate_layer_geometry_readiness(
        &[("A".into(), &layer), ("B".into(), &layer)],
        &0.into(),
    );
    let pair = warning(&rows);
    assert_eq!(pair.total_area, 1.);
    assert_eq!(pair.locations, [[2., 3.]; 8]);
}

/// No check can publish warmed results during a shared refusal.
/// Retrying the same owners in a fresh budget must reproduce the report.
#[test]
fn layer_reviews_obey_shared_denial_and_retry() {
    let land = strip(0., 1.);
    let layer = regions_to_profile(&[&land, &land], None).unwrap();
    let run = || {
        [
            layer_sanity("A", &layer, Some(&1.into())),
            tiny_layer_feature_readiness("A", &layer, &4.into()),
            skinny_layer_feature_readiness("A", &layer, &2.into(), &0.into()),
            duplicate_layer_island_readiness("A", &layer, &0.into()),
            duplicate_layer_geometry_readiness(
                &[("A".into(), &layer), ("B".into(), &layer)],
                &0.into(),
            ),
        ]
    };
    let warm = run();
    for rows in &warm {
        warning(rows);
    }
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for rows in run() {
                assert_eq!(rows.len(), 1);
                assert_eq!(rows[0].check, "geometry-uncertainty");
            }
        },
    );
    assert!(denied.result.is_err());
    assert_eq!(
        serde_json::to_vec(&warm).unwrap(),
        serde_json::to_vec(&run()).unwrap()
    );
}

/// Two files can have the same label. Preserve the caller's tie order
/// with a separate occurrence so neither refusal aliases the other.
#[test]
fn same_named_sources_keep_distinct_diagnostics() {
    let bad = empty_profile(None).with_exact_construction_error("bad file");
    let rows =
        duplicate_layer_geometry_readiness(&[("A".into(), &bad), ("A".into(), &bad)], &0.into());
    assert_eq!(rows.len(), 2);
    assert_ne!(rows[0].id, rows[1].id);
    assert_ne!(rows[0].evidence_id, rows[1].evidence_id);
    for (i, row) in rows.iter().enumerate() {
        assert_eq!(row.subjects[0].id, "A");
        assert_eq!(row.subjects[1].kind, "occurrence");
        assert_eq!(row.subjects[1].id, i.to_string());
    }
}

/// Two same-named sources that match a third layer produce distinct
/// pair evidence, even when all three filled sets are identical.
#[test]
fn repeated_layer_labels_preserve_pair_identity() {
    let land = strip(0., 1.);
    let rows = duplicate_layer_geometry_readiness(
        &[
            ("A".into(), &land),
            ("B".into(), &land),
            ("A".into(), &land),
        ],
        &0.into(),
    );
    assert_eq!(rows.len(), 3);
    let pairs: Vec<_> = rows.iter().filter(|r| r.layers == ["A", "B"]).collect();
    assert_eq!(pairs.len(), 2);
    assert_ne!(pairs[0].id, pairs[1].id);
    assert_ne!(pairs[0].evidence_id, pairs[1].evidence_id);
    for (i, pair) in pairs.iter().enumerate() {
        assert_eq!(pair.subjects[0].kind, "left-layer-occurrence");
        assert_eq!(pair.subjects[0].id, i.to_string());
        assert_eq!(pair.total_area, 4.);
    }
}
