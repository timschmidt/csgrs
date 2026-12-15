//! Native disk review across assembly, mechanical, thermal and board checks.

use super::{board, drill, finger, uncertain, unknown_zero};
use crate::checks::*;
use crate::kicad::{BoardModel, CopperKind};
use crate::scalar::scalar;
use crate::{Scalar, Violation};

/// Supply a hot unit pad and an unplated mechanical hole at its center.
fn fixture() -> BoardModel {
    let mut hole = drill(0.into(), 0.into(), 2.into());
    hole.plated = false;
    let mut model = board(vec![hole]);
    let mut pad = finger(0.);
    pad.net = Some("HEATER".into());
    model.copper.push(pad);
    model
}

/// Review non-plated holes from the board without a sidecar.
fn component(model: &BoardModel, distance: &Scalar) -> Vec<Violation> {
    component_hole_clearance_readiness(model, &[], &[], distance, &0.into())
}

/// Use the same nominal area cutoff as component review.
fn thermal(model: &BoardModel, distance: &Scalar) -> Vec<Violation> {
    thermal_mechanical_keepout_readiness(model, &[], &[], distance, &0.into())
}

/// Use the hardware rule with a unit diameter floor.
fn mounting(model: &BoardModel, distance: &Scalar) -> Vec<Violation> {
    mounting_hole_copper_keepout_readiness(model, &[], distance, &0.into())
}

/// Require the entire square and its layer, excluding marker-only fallback.
fn unit_square(findings: &[Violation], check: &str) {
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(findings[0].check, check, "{findings:?}");
    assert_eq!(findings[0].total_area, 1.);
    assert_eq!(findings[0].layers[0], "F.Cu");
}

/// The hole center belongs to the zone, but the overlap has area one,
/// smaller than the disk. A strict area cutoff of one excludes it.
#[test]
fn plane_area_gate_uses_intersection_even_when_center_is_inside() {
    let mut model = fixture();
    model.copper[0].kind = CopperKind::Zone;
    let hits = plane_clearance_readiness(&model, &[], &scalar("0.99"));
    unit_square(&hits, "plane-clearance-readiness");
    assert_eq!(hits[0].layers, ["F.Cu", "KiCad NPTH drills"]);
    assert!(plane_clearance_readiness(&model, &[], &1.into()).is_empty());
}

/// The whole zone fits inside a hole much larger than a finite report radius.
#[test]
fn plane_keeps_native_diameter() {
    let mut model = fixture();
    model.copper[0].kind = CopperKind::Zone;
    model.drills[0].diameter = scalar("1e400");
    unit_square(
        &plane_clearance_readiness(&model, &[], &0.into()),
        "plane-clearance-readiness",
    );
}

/// Large clearance cannot disable the hot-pad overlap check.
#[test]
fn thermal_keeps_native_radius() {
    unit_square(
        &thermal(&fixture(), &scalar("1e400")),
        "thermal-mechanical-keepout-readiness",
    );
}

/// The assembly check accepts the same native upper bound.
#[test]
fn component_keeps_native_radius() {
    unit_square(
        &component(&fixture(), &scalar("1e400")),
        "component-hole-clearance-readiness",
    );
}

/// Area findings for mounting holes do not need finite drill markers.
#[test]
fn mounting_keeps_native_radius_and_center() {
    let mut model = fixture();
    model.drills[0].diameter = scalar("4e400");
    model.drills[0].location[0] = scalar("1e400");
    let hits = mounting(&model, &1.into());
    unit_square(&hits, "mounting-hole-copper-keepout-readiness");
    assert!(hits[0].locations.is_empty());
}

/// An unprojectable remote hole cannot replace an independent area finding.
#[test]
fn remote_holes_do_not_need_markers() {
    let mut model = fixture();
    let mut remote = model.drills[0].clone();
    remote.location[0] = scalar("1e400");
    model.drills.insert(0, remote);
    for check in [component, thermal, mounting] {
        let hits = check(&model, &0.into());
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert_eq!(hits[0].total_area, 1., "{hits:?}");
    }
}

/// Undecided diameter order must not panic or cost a valid sibling its hit.
#[test]
fn unresolved_mechanical_sort_key_is_local() {
    let mut model = fixture();
    let mut bad = model.drills[0].clone();
    bad.diameter = unknown_zero();
    model.drills[0].diameter = 0.into();
    model.drills.push(bad);
    for check in [component, thermal] {
        let hits = check(&model, &1.into());
        assert_eq!(hits.len(), 2, "{hits:?}");
        assert_eq!(hits[0].total_area, 1.);
        uncertain(&hits[1..]);
        assert_eq!(hits[1].layers, [model.source.clone()]);
    }
}

/// Positive clearance cannot make a negative input diameter valid.
#[test]
fn assembly_checks_reject_negative_diameter_before_expansion() {
    let mut model = fixture();
    model.drills[0].diameter = (-1).into();
    for check in [component, thermal] {
        uncertain(&check(&model, &2.into()));
    }
}

/// Preserve both area findings around a failed report conversion.
#[test]
fn failed_marker_does_not_erase_neighboring_pads() {
    let mut model = fixture();
    let mut bad = model.copper[0].clone();
    bad.location[0] = scalar("1e400");
    bad.layer = "B.Cu".into();
    model.copper.extend([bad, model.copper[0].clone()]);
    for check in [component, thermal] {
        let hits = check(&model, &0.into());
        assert_eq!(hits.len(), 3, "{hits:?}");
        assert_eq!(hits[0].total_area, 1.);
        uncertain(&hits[1..2]);
        assert_eq!(hits[1].layers, ["B.Cu"]);
        assert_eq!(hits[2].total_area, 1.);
    }
}

/// Press-fit and solder checks exempt same-net pads. Only solder
/// review includes pure boundary contact with an unrelated pad.
#[test]
fn process_rules_keep_their_distinct_contact_semantics() {
    let mut model = fixture();
    model.drills[0].plated = true;
    model.drills[0].net = Some("PIN".into());
    model.copper[0].net = Some("PIN".into());
    model.copper.push(finger(1.5));
    let solder = selective_wave_solder_keepout_readiness(&model, &[], &0.into(), &0.into());
    assert_eq!(solder.len(), 1);
    assert_eq!(solder[0].check, "selective-wave-solder-keepout-readiness");
    assert_eq!(solder[0].total_area, 0.);
    assert_eq!(solder[0].locations, [[0., 0.], [1.5, 0.]]);
    assert!(press_fit_keepout_readiness(&model, &[], &0.into(), &0.into()).is_empty());
    for (check, name) in [
        (
            selective_wave_solder_keepout_readiness
                as fn(&BoardModel, &[String], &Scalar, &Scalar) -> Vec<Violation>,
            "selective-wave-solder-keepout-readiness",
        ),
        (press_fit_keepout_readiness, "press-fit-keepout-readiness"),
    ] {
        unit_square(&check(&model, &[], &scalar("1e400"), &0.into()), name);
    }
}

/// Build two unit pads on the same layer separated by a unit gap.
fn pair_on_nets(a: &str, b: &str) -> BoardModel {
    let mut model = board(vec![]);
    model.copper = vec![finger(0.), finger(2.)];
    model.copper[0].net = Some(a.into());
    model.copper[1].net = Some(b.into());
    model
}

/// A distant search limit includes the available same-layer ground.
#[test]
fn return_path_accepts_native_distance() {
    let model = pair_on_nets("USB", "GND");
    assert_eq!(
        return_path_proximity_readiness(&model, &[], &0.into()).len(),
        1
    );
    assert!(return_path_proximity_readiness(&model, &[], &scalar("1e400")).is_empty());
}

/// Expanding the RF square covers the entire GPIO neighbor.
#[test]
fn rf_accepts_native_clearance() {
    let model = pair_on_nets("RF", "GPIO");
    unit_square(
        &rf_keepout_readiness(&model, &scalar("1e400"), &[], &0.into()),
        "rf-keepout-readiness",
    );
}

/// Expanding the HV square covers the entire GPIO neighbor.
#[test]
fn voltage_accepts_native_clearance() {
    let model = pair_on_nets("HV", "GPIO");
    unit_square(
        &voltage_clearance_readiness(&model, &scalar("1e400"), &[], &0.into()),
        "voltage-clearance-readiness",
    );
}

/// Expanding the ADC square covers the entire PWM neighbor.
#[test]
fn signal_accepts_native_clearance() {
    let model = pair_on_nets("ADC", "PWM");
    unit_square(
        &sensitive_net_spacing_readiness(&model, &scalar("1e400"), &[], &0.into()),
        "sensitive-net-spacing-readiness",
    );
}

/// A signed shrink must not be applied twice when scheduling the disk.
/// The 1/8 square lies in the disk of radius 1/2 and away from its center.
#[test]
fn mounting_shrink_retains_the_inner_disk() {
    let mut model = fixture();
    model.copper[0].region = crate::geometry::polygons_to_profile(
        vec![crate::geometry::rect_polygon(
            [0.25, 0.],
            [0.125, 0.125],
            0.,
        )],
        None,
    );
    let hits = mounting(&model, &scalar("-0.5"));
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert_eq!(hits[0].check, "mounting-hole-copper-keepout-readiness");
    assert_eq!(hits[0].total_area, 1. / 64.);
}

/// The mounting boundary band extends a second clearance beyond the
/// disk. Its closed outer endpoint gives a marker-only warning.
#[test]
fn mounting_includes_second_band_endpoint() {
    let mut model = fixture();
    model.copper = vec![finger(2.5), finger(2.5001)];
    let hits = mounting(&model, &scalar("0.5"));
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert_eq!(hits[0].check, "mounting-hole-copper-keepout-readiness");
    assert!(hits[0].polygons.is_empty());
    assert_eq!(hits[0].locations, [[0., 0.], [2.5, 0.]]);
}

/// A malformed selected zone must preserve good findings on both sides
/// and identify both the copper layer and the non-plated source.
#[test]
fn plane_retains_failed_zone_and_adjacent_hits() {
    let mut model = fixture();
    model.copper[0].kind = CopperKind::Zone;
    let mut invalid = model.copper[0].clone();
    invalid.layer = "In1.Cu".into();
    invalid.region = crate::geometry::polygons_to_profile(
        vec![crate::geometry::polygon_from_points(vec![])],
        None,
    );
    model.copper.extend([invalid, model.copper[0].clone()]);
    let hits = plane_clearance_readiness(&model, &[], &0.into());
    assert_eq!(hits.len(), 3, "{hits:?}");
    unit_square(&hits[..1], "plane-clearance-readiness");
    uncertain(&hits[1..2]);
    assert_eq!(hits[1].layers, ["In1.Cu", "KiCad NPTH drills"]);
    unit_square(&hits[2..], "plane-clearance-readiness");
}

/// Shared solver denial rejects the entire review and does not poison
/// the next review of the same native model.
#[test]
fn denied_keepouts_retry_in_a_fresh_scope() {
    let model = fixture();
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for check in [component, thermal, mounting] {
                let hits = check(&model, &0.into());
                uncertain(&hits);
                assert!(
                    hits[0]
                        .message
                        .as_deref()
                        .unwrap()
                        .contains("budget exhausted")
                );
            }
        },
    );
    assert!(denied.result.is_err());
    for check in [component, thermal, mounting] {
        let hits = check(&model, &0.into());
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].total_area, 1.);
    }
}

/// A board and sidecar in reverse X order must produce ordered findings
/// without inserting plated sources or merging coincident holes.
#[test]
fn mechanical_review_orders_sidecars_and_preserves_duplicates() {
    let mut model = fixture();
    model.drills[0].location[0] = scalar("0.25");
    let mut early = model.drills[0].clone();
    early.location[0] = scalar("-0.25");
    let extra = [early.clone(), drill(0.into(), 0.into(), 2.into()), early];
    for check in [
        component_hole_clearance_readiness,
        thermal_mechanical_keepout_readiness,
    ] {
        let hits = check(&model, &extra, &[], &0.into(), &0.into());
        assert_eq!(hits.len(), 3, "{hits:?}");
        assert!(hits.iter().all(|v| v.total_area == 1.));
        assert_eq!(
            hits.iter().map(|v| v.locations[0][0]).collect::<Vec<_>>(),
            [-0.25, -0.25, 0.25]
        );
    }
}

/// A middle hole without a reportable marker must not erase the two
/// otherwise unbonded holes. Explicit plated ground intent needs no marker.
#[test]
fn bonding_keeps_independent_holes() {
    for (plated, check) in [
        (
            false,
            mounting_hole_grounding_readiness
                as fn(&BoardModel, &[String], &Scalar) -> Vec<Violation>,
        ),
        (true, mounting_hole_plating_intent_readiness),
    ] {
        let mut model = board(vec![
            drill(0.into(), 0.into(), 2.into()),
            drill(scalar("1e400"), 0.into(), 2.into()),
            drill(5.into(), 0.into(), 2.into()),
        ]);
        for hole in &mut model.drills {
            hole.plated = plated;
        }
        let hits = check(&model, &[], &1.into());
        assert_eq!(hits.len(), 3, "{hits:?}");
        assert_eq!(hits[0].locations, [[0., 0.]]);
        uncertain(&hits[1..2]);
        assert_eq!(hits[1].layers, [model.source.clone()]);
        assert_eq!(hits[2].locations, [[5., 0.]]);
        model.drills[1].net = Some("GND".into());
        assert_eq!(
            check(&model, &[], &1.into()).len(),
            if plated { 2 } else { 3 }
        );
    }
}
