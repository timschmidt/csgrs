//! Exercise native spread, zone membership and warning markers through the public checks.

use super::{board, drill, finger, uncertain, unknown_zero};
use crate::checks::{
    mounting_hole_distribution_readiness, thermal_via_distribution_readiness, thermal_via_readiness,
};
use crate::kicad::{BoardModel, CopperKind};
use crate::scalar::scalar;
use crate::{Scalar, Violation};

/// Place eligible, diameter-four hardware holes at the supplied native XY pairs.
fn hardware(points: impl IntoIterator<Item = [Scalar; 2]>, minimum: &Scalar) -> Vec<Violation> {
    let model = board(
        points
            .into_iter()
            .map(|[x, y]| drill(x, y, 4.into()))
            .collect(),
    );
    mounting_hole_distribution_readiness(&model, minimum)
}

/// Place two same-net via anchors in the interior of a unit square.
fn cluster(net: &str, layer: &str) -> BoardModel {
    let mut model = board(vec![]);
    for (kind, x) in [
        (CopperKind::Zone, 0.),
        (CopperKind::Via, 0.),
        (CopperKind::Via, 0.25),
    ] {
        let mut feature = finger(x);
        feature.kind = kind;
        feature.net = Some(net.into());
        feature.layer = layer.into();
        model.copper.push(feature);
    }
    model
}

/// Require at least two records and no extra boundary tolerance.
fn distribution(model: &BoardModel, minimum: &Scalar) -> Vec<Violation> {
    thermal_via_distribution_readiness(model, &[], 2, minimum, &0.into())
}

/// Sorting requires a decided X order even when a preview policy is active.
#[test]
fn hardware_unresolved_x_order_is_reported() {
    let points = [[0.into(), 0.into()], [unknown_zero(), 1.into()]];
    let _ = hypercurve::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, || {
        uncertain(&hardware(points, &2.into()));
    });
}

/// An equal X coordinate delegates to a fallible Y comparison.
#[test]
fn hardware_unresolved_y_order_is_reported() {
    uncertain(&hardware(
        [[0.into(), 0.into()], [0.into(), unknown_zero()]],
        &2.into(),
    ));
}

/// Distinct X values sort, but the middle point cannot be certified
/// collinear or discarded as an interior point.
#[test]
fn hardware_undecided_turn_is_not_a_cluster_certificate() {
    uncertain(&hardware(
        [
            [0.into(), 0.into()],
            [1.into(), unknown_zero()],
            [2.into(), 0.into()],
        ],
        &3.into(),
    ));
}

/// A strictly positive rule can still be undecidable at the span.
#[test]
fn hardware_undecided_limit_is_not_a_shortfall() {
    uncertain(&hardware(
        [[0.into(), 0.into()], [1.into(), 0.into()]],
        &(Scalar::one() + unknown_zero()),
    ));
}

/// The spread meets the limit. No report marker is needed for either endpoint.
#[test]
fn hardware_does_not_project_a_passing_span() {
    let far = scalar("1e400");
    assert!(
        hardware(
            [[far.clone(), 0.into()], [&far + Scalar::from(5), 0.into()]],
            &5.into()
        )
        .is_empty()
    );
}

/// An undecidable equality on a zone must block a warning, even though
/// the field meets the count threshold.
#[test]
fn thermal_undecided_limit_is_not_a_shortfall() {
    let hits = distribution(&cluster("VOUT", "F.Cu"), &(scalar("0.25") + unknown_zero()));
    uncertain(&hits);
    assert_eq!(hits[0].layers(), ["F.Cu"]);
}

/// Coordinate ordering remains fallible after both centers are classified inside.
#[test]
fn thermal_unresolved_order_is_reported() {
    let mut model = cluster("VOUT", "F.Cu");
    model.copper[2].location[0] = unknown_zero();
    uncertain(&distribution(&model, &1.into()));
}

/// A via can also match through overlapping copper. Its authored anchor
/// determines the spread even when that anchor cannot be drawn.
#[test]
fn thermal_does_not_project_a_passing_span() {
    let mut model = cluster("VOUT", "F.Cu");
    model.copper[2].location[0] = scalar("1e400");
    assert!(distribution(&model, &1.into()).is_empty());
}

/// One zone needs an unrepresentable warning marker. Both other
/// clusters must survive, with all matching vias in board order.
#[test]
fn thermal_local_marker_failure_keeps_neighboring_zones() {
    let mut model = cluster("VOUT", "F.Cu");
    let mut bad = cluster("VBUS", "In1.Cu");
    bad.copper[2].location[0] = scalar("1e400");
    model.copper.extend(bad.copper);
    model.copper.extend(cluster("VCC", "B.Cu").copper);
    let hits = distribution(&model, &scalar("2e400"));
    assert_eq!(hits.len(), 3, "{hits:?}");
    uncertain(&hits[1..2]);
    for (hit, layer) in hits.iter().zip(["F.Cu", "In1.Cu", "B.Cu"]) {
        assert_eq!(hit.layers(), [layer]);
        if layer != "In1.Cu" {
            assert_eq!(hit.check(), "thermal-via-distribution-readiness");
            assert_eq!(hit.locations(), [[0., 0.], [0.25, 0.]]);
        }
    }
}

/// A failed report marker on the middle zone cannot cancel two
/// independent via-count shortfalls.
#[test]
fn thermal_count_keeps_independent_zones() {
    let mut model = cluster("VOUT", "F.Cu");
    let mut bad = cluster("VBUS", "In1.Cu");
    bad.copper[0].location[0] = scalar("1e400");
    model.copper.extend(bad.copper);
    model.copper.extend(cluster("VCC", "B.Cu").copper);
    let hits = thermal_via_readiness(&model, &[], 3, &0.into());
    assert_eq!(hits.len(), 3, "{hits:?}");
    uncertain(&hits[1..2]);
    assert_eq!(hits[0].check(), "thermal-via-readiness");
    assert_eq!(hits[2].check(), "thermal-via-readiness");
    assert_eq!(hits[1].layers(), ["In1.Cu"]);
}

/// A failed zone definition cannot become evidence of adequate spread
/// by excluding every nearby via during candidate selection.
#[test]
fn thermal_bad_zone_does_not_erase_valid_clusters() {
    let mut model = cluster("VOUT", "F.Cu");
    let mut bad = cluster("VBUS", "In1.Cu");
    bad.copper[0].region = crate::geometry::polygons_to_profile(
        vec![crate::geometry::polygon_from_points(vec![])],
        None,
    );
    model.copper.extend(bad.copper);
    model.copper.extend(cluster("VCC", "B.Cu").copper);
    for hits in [
        distribution(&model, &1.into()),
        thermal_via_readiness(&model, &[], 3, &0.into()),
    ] {
        assert_eq!(hits.len(), 3, "{hits:?}");
        uncertain(&hits[1..2]);
        assert_eq!(hits[0].layers(), ["F.Cu"]);
        assert_eq!(hits[1].layers(), ["In1.Cu"]);
        assert_eq!(hits[2].layers(), ["B.Cu"]);
    }
}

/// Put one unreportable anchor between two ordinary power pads.
fn three_pads() -> BoardModel {
    let mut model = board(vec![]);
    for x in [-0.25, 0., 0.25] {
        let mut pad = finger(x);
        pad.net = Some("VOUT".into());
        model.copper.push(pad);
    }
    model.copper[1].location[0] = scalar("1e400");
    model
}

/// Require stable positions for the failed candidate and both valid warnings.
fn neighbors(hits: &[Violation], name: &str, failure_source: &str) {
    assert_eq!(hits.len(), 3, "{hits:?}");
    assert_eq!(hits[0].check(), name);
    uncertain(&hits[1..2]);
    assert_eq!(hits[1].layers(), [failure_source]);
    assert_eq!(hits[2].check(), name);
    for (i, x) in [(0, -0.25), (2, 0.25)] {
        assert_eq!(hits[i].layers(), ["F.Cu"]);
        assert_eq!(hits[i].locations()[0], [x, 0.]);
    }
}

/// A heat-spreading proxy needs a finite marker only for the failed feature.
#[test]
fn heat_spreading_keeps_reportable_pads() {
    neighbors(
        &crate::checks::thermal_copper_area_readiness(&three_pads(), &[], &1.into()),
        "thermal-copper-area-readiness",
        "native drill fixture",
    );
}

/// Exposed-pad review must preserve both neighboring missing-via findings.
#[test]
fn exposed_pad_keeps_reportable_pads() {
    neighbors(
        &crate::checks::thermal_pad_via_readiness(&three_pads(), &[], &1.into()),
        "thermal-pad-via-readiness",
        "F.Cu",
    );
}

/// Never presume a pad large enough when its minimum extent ties an
/// unresolved threshold. Equality for an exact rule remains eligible.
#[test]
fn exposed_pad_requires_a_decided_dimension() {
    let mut model = three_pads();
    model.copper.truncate(1);
    let check = crate::checks::thermal_pad_via_readiness;
    let hits = check(&model, &[], &1.into());
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].check(), "thermal-pad-via-readiness");
    uncertain(&check(&model, &[], &(Scalar::one() + unknown_zero())));
}

/// One valid overlapping via proves existence despite a previous
/// unusable same-net candidate. An unusable candidate alone cannot.
#[test]
fn exposed_pad_accepts_certified_alternative_via() {
    let mut model = cluster("VOUT", "F.Cu");
    model.copper[0].kind = CopperKind::Pad;
    model.copper[1].region = crate::geometry::polygons_to_profile(
        vec![crate::geometry::polygon_from_points(vec![])],
        None,
    );
    let check = crate::checks::thermal_pad_via_readiness;
    assert!(check(&model, &[], &1.into()).is_empty());
    model.copper.pop();
    uncertain(&check(&model, &[], &1.into()));
}

/// Preserve same-net relief findings on both sides of an invalid marker.
#[test]
fn thermal_relief_keeps_reportable_pairs() {
    let mut model = three_pads();
    model.copper.push(cluster("VOUT", "F.Cu").copper.remove(0));
    neighbors(
        &crate::checks::thermal_relief_readiness(&model, &[], &0.into()),
        "thermal-relief-readiness",
        "F.Cu",
    );
}

/// Each power pad overlaps the same unrelated, non-hot neighbor.
#[test]
fn hot_spacing_keeps_reportable_pairs() {
    let mut model = three_pads();
    model.copper.push(finger(0.));
    neighbors(
        &crate::checks::hot_component_spacing_readiness(&model, &[], &0.into(), &0.into()),
        "hot-component-spacing-readiness",
        "F.Cu",
    );
}

/// A tied maximum reports the first hull diagonal only on strict shortfall.
#[test]
fn hardware_equal_diagonals_have_stable_markers() {
    let points = [[4, 0], [0, 3], [0, 0], [4, 3]].map(|xy| xy.map(Scalar::from));
    assert!(hardware(points.clone(), &5.into()).is_empty());
    let hits = hardware(points, &6.into());
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].locations(), [[0., 0.], [4., 3.]]);
}

/// An interior anchor suffices even when its copper is far away.
/// Neither the other net nor the other layer can extend this field.
#[test]
fn thermal_detached_anchor_counts_only_on_its_net_and_layer() {
    let mut model = cluster("VOUT", "F.Cu");
    model.copper[2].region = finger(100.).region;
    for (net, layer) in [("VOUT", "B.Cu"), ("VBUS", "F.Cu")] {
        let mut other = cluster(net, layer).copper.remove(1);
        other.location[0] = scalar("-0.25");
        model.copper.push(other);
    }
    assert!(thermal_via_readiness(&model, &[], 2, &0.into()).is_empty());
    assert!(distribution(&model, &scalar("0.25")).is_empty());
    let hits = distribution(&model, &scalar("0.26"));
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].locations(), [[0., 0.], [0.25, 0.]]);
}

/// A shared denial blocks even warm queries. Both checks remain retryable.
#[test]
fn spread_rejects_denied_work_then_retries() {
    let model = cluster("VOUT", "F.Cu");
    let vias = || distribution(&model, &1.into());
    let holes = || hardware([[0.into(), 0.into()], [1.into(), 0.into()]], &2.into());
    let before = [vias(), holes()];
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            uncertain(&vias());
            uncertain(&holes());
        },
    );
    assert!(denied.result.is_err());
    for (first, retry) in before.iter().zip([vias(), holes()]) {
        assert_eq!(retry.len(), 1);
        assert_eq!(retry[0].locations().len(), 2);
        assert_eq!(retry[0].locations(), first[0].locations());
        assert_eq!(retry[0].check(), first[0].check());
    }
}
