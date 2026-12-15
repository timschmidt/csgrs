//! Native continuity, isolation and power review controls.

use super::*;
use crate::kicad::DrillFeature;

/// Keep the authored X coordinate separate from the disk's native diameter.
fn hole(x: Scalar, diameter: Scalar) -> DrillFeature {
    DrillFeature {
        location: [x, Scalar::zero()],
        diameter,
        net: None,
        plated: false,
    }
}

/// Construct one routed zone with two units of empty space between its pieces.
fn divided_zone() -> CopperFeature {
    let mut zone = square("SIG", 0);
    zone.kind = CopperKind::Zone;
    zone.region = combine_regions(vec![rectangle(-2., 2.), rectangle(2., 2.)]).unwrap();
    zone
}

/// Test at zero gap on every layer unless the case supplies its own threshold.
fn islands(b: &BoardModel) -> Vec<Violation> {
    same_net_island_readiness(b, &[], &Scalar::zero())
}

/// One source can carry disjoint material. A covering bridge reunites it.
#[test]
fn connectivity_separates_material_inside_one_zone() {
    let mut b = board(vec![divided_zone()]);
    let v = islands(&b);
    ordinary(&v, 1, "same-net-island-readiness");
    assert_eq!(v[0].locations.len(), 2);
    let mut xs = v[0].locations.iter().map(|p| p[0]).collect::<Vec<_>>();
    xs.sort_by(f64::total_cmp);
    assert_eq!(xs, [-2., 2.]);
    assert!(same_net_island_readiness(&b, &[], &Scalar::from(2)).is_empty());
    let mut bridge = square("SIG", 0);
    bridge.region = rectangle(0., 3.);
    b.copper.push(bridge);
    assert!(islands(&b).is_empty());
}

/// A hole is part of its surrounding profile. A separate island inside
/// it stays disconnected until the closed one-unit clearance is admitted.
#[test]
fn connectivity_respects_holes_and_nested_islands() {
    let mut zone = square("SIG", 0);
    zone.region = difference_for_check(
        &rectangle(0., 8.),
        &rectangle(0., 4.),
        "nested-zone",
        vec!["F.Cu".into()],
    )
    .unwrap();
    assert!(islands(&board(vec![zone.clone()])).is_empty());
    zone.region = combine_regions(vec![zone.region, rectangle(0., 2.)]).unwrap();
    let b = board(vec![zone]);
    let v = islands(&b);
    ordinary(&v, 1, "same-net-island-readiness");
    assert_eq!(v[0].locations.len(), 2);
    assert!(same_net_island_readiness(&b, &[], &Scalar::one()).is_empty());
}

/// Canonical empty copper cannot form an island, even with a bad anchor.
#[test]
fn connectivity_ignores_empty_material_but_validates_failed_sources() {
    let mut empty = square("SIG", 3);
    empty.region = crate::geometry::empty_profile(None);
    empty.location[0] = scalar("1e400");
    assert!(islands(&board(vec![square("SIG", 0), empty.clone()])).is_empty());
    uncertain(&islands(&board(vec![damaged(empty)])));
}

/// A refused direct edge matters only if no certified alternate path joins its ends.
#[test]
fn connectivity_requires_only_edges_across_components() {
    let mut b = board(vec![square("SIG", 0), square("SIG", 2)]);
    let tolerance = Scalar::one() + unknown_zero();
    let run = |b: &BoardModel| same_net_island_readiness(b, &[], &tolerance);
    uncertain(&run(&b));
    let mut bridge = square("SIG", 1);
    bridge.region = rectangle(1., 3.);
    b.copper.push(bridge);
    assert!(run(&b).is_empty());
    b.copper.push(square("SIG", 8));
    let v = run(&b);
    ordinary(&v, 1, "same-net-island-readiness");
    assert_eq!(v[0].locations, [[0., 0.], [8., 0.]]);
}

/// Require ordered independent hits on both sides of one failed query.
fn retained(v: &[Violation], rule: &str) {
    assert_eq!(v.len(), 3, "{v:?}");
    ordinary(&v[..1], 1, rule);
    uncertain(&v[1..2]);
    ordinary(&v[2..], 1, rule);
}

/// Preserve separate nets after either native construction or marker failure.
#[test]
fn connectivity_isolates_failed_groups() {
    for damaged_input in [true, false] {
        let mut bad = square("B", 3);
        if damaged_input {
            bad = damaged(bad);
        } else {
            bad.location[0] = scalar("1e400");
        }
        let b = board(vec![
            square("C", 0),
            square("A", 0),
            square("B", 0),
            bad,
            square("C", 3),
            square("A", 3),
        ]);
        let v = islands(&b);
        retained(&v, "same-net-island-readiness");
        for (i, net) in [(0, "net A "), (2, "net C ")] {
            assert!(v[i].message.as_deref().unwrap().contains(net));
            assert_eq!(v[i].locations, [[0., 0.], [3., 0.]]);
        }
    }
}

/// An isolated circle beyond the report range cannot mask the real short.
#[test]
fn connectivity_short_keeps_native_candidates() {
    let mut remote = square("C", 0);
    remote.location[0] = scalar("1e400");
    remote.region = crate::PcbRegion::new(
        crate::geometry::circle_region(&remote.location, &Scalar::one()).unwrap(),
        None,
    );
    let b = board(vec![square("A", 0), square("B", 0), remote]);
    let v = different_net_short_readiness(&b, &[], &Scalar::one());
    ordinary(&v, 1, "different-net-short-readiness");
    assert_eq!(v[0].severity, crate::Severity::Error);
    assert!(v[0].polygons.is_empty());
    assert_eq!(v[0].locations.len(), 2);
}

/// Short reports need two finite anchors even when the overlap has area.
#[test]
fn connectivity_short_pairs_survive_bad_markers() {
    let mut bad = square("B", 0);
    bad.location[0] = scalar("1e400");
    let b = board(vec![square("A", 0), square("B", 0), bad, square("B", 0)]);
    retained(
        &different_net_short_readiness(&b, &[], &Scalar::zero()),
        "different-net-short-readiness",
    );
}

/// The disk covers the entire segment even when its diameter cannot fit binary64.
#[test]
fn connectivity_drill_superrange_diameter() {
    let b = board(vec![square("SIG", 0)]);
    let v = same_net_drill_break_readiness(
        &b,
        &[hole(0.into(), scalar("1e400"))],
        &[],
        &Scalar::zero(),
    );
    ordinary(&v, 1, "same-net-drill-break-readiness");
    assert_eq!(v[0].severity, crate::Severity::Error);
    assert_eq!(v[0].polygons.len(), 1);
    assert_eq!(v[0].polygons[0].area, 1.);
    assert_eq!(v[0].locations, [[0., 0.], [0., 0.]]);
}

/// Tangency has no filled overlap. The area gate filters polygons only.
#[test]
fn connectivity_drill_contact_and_area() {
    let b = board(vec![square("SIG", 0)]);
    let v = same_net_drill_break_readiness(
        &b,
        &[
            hole(1.into(), 1.into()),
            hole(0.into(), 2.into()),
            hole(0.into(), 0.into()),
        ],
        &[],
        &Scalar::one(),
    );
    ordinary(&v, 1, "same-net-drill-break-readiness");
    assert_eq!(v[0].severity, crate::Severity::Error);
    assert!(v[0].polygons.is_empty());
    assert_eq!(v[0].locations, [[0., 0.], [0., 0.]]);
}

/// A far unreportable center needs no marker. An invalid diameter remains
/// uncertain between the board drill and the later sidecar intersection.
#[test]
fn connectivity_drill_failures_are_local() {
    let mut b = board(vec![square("SIG", 0)]);
    b.drills.push(hole(0.into(), 2.into()));
    let extra = [
        hole(scalar("1e400"), 1.into()),
        hole(0.into(), (-1).into()),
        hole(0.into(), 1.into()),
    ];
    let v = same_net_drill_break_readiness(&b, &extra, &[], &Scalar::zero());
    retained(&v, "same-net-drill-break-readiness");
    assert!(
        v[1].message
            .as_deref()
            .unwrap()
            .contains("negative drill diameter")
    );
    assert_eq!(v[0].polygons[0].area, 1.);
    assert!(v[2].polygons[0].area < 1.);
}

/// A single defective trace must not stop review of a shared disk.
#[test]
fn connectivity_drill_pairs_survive_failed_regions() {
    let b = board(vec![
        square("A", 0),
        damaged(square("B", 0)),
        square("C", 0),
    ]);
    let v = same_net_drill_break_readiness(&b, &[hole(0.into(), 2.into())], &[], &Scalar::zero());
    retained(&v, "same-net-drill-break-readiness");
    assert_eq!(v[1].layers, ["F.Cu"]);
}

/// Keep the two distinct switch and inductor exemptions under unit clearance.
fn power(b: &BoardModel, inductor: bool) -> Vec<Violation> {
    if inductor {
        inductor_copper_keepout_readiness(b, &[], Scalar::one(), &Scalar::zero())
    } else {
        switch_node_keepout_readiness(b, &[], Scalar::one(), &Scalar::zero())
    }
}

/// Both power checks retain anchor pairs for overlap and for exact equality.
#[test]
fn connectivity_power_retains_markers_and_pair_failures() {
    for (inductor, check) in [
        (false, "switch-node-keepout-readiness"),
        (true, "inductor-copper-keepout-readiness"),
    ] {
        let mut bad = square("ADC", -1);
        bad.location[0] = scalar("1e400");
        for invalid in [bad, damaged(square("ADC", -1))] {
            let b = board(vec![
                square("LX", 0),
                square("ADC", 1),
                invalid,
                square("ADC", 2),
            ]);
            let v = power(&b, inductor);
            retained(&v, check);
            assert_eq!(v[0].locations, [[0., 0.], [1., 0.]]);
            assert_eq!(v[0].polygons.len(), 1);
            assert_eq!(v[2].locations, [[0., 0.], [2., 0.]]);
            assert!(v[2].polygons.is_empty());
        }
    }
}

/// Power checks remain directional and retain different ground exemptions.
#[test]
fn connectivity_power_direction_and_ground() {
    let b = board(vec![square("SW", 0), square("LX", 1), square("GND", 2)]);
    ordinary(&power(&b, false), 2, "switch-node-keepout-readiness");
    ordinary(&power(&b, true), 4, "inductor-copper-keepout-readiness");
    assert!(inductor_copper_keepout_readiness(&b, &[], Scalar::zero(), &Scalar::zero()).is_empty());
    uncertain(&inductor_copper_keepout_readiness(
        &b,
        &[],
        unknown_zero(),
        &Scalar::zero(),
    ));
}

/// Shared denial must outrank even empty selectors. A fresh scope recovers.
#[test]
fn connectivity_empty_denial_and_retry() {
    let b = board(vec![]);
    let run = || {
        [
            islands(&b),
            orphaned_zone_readiness(&b, &[], &Scalar::zero()),
            differential_pair_return_readiness(&b, &[], &Scalar::zero()),
            different_net_short_readiness(&b, &[], &Scalar::zero()),
            same_net_drill_break_readiness(&b, &[], &[], &Scalar::zero()),
            power(&b, true),
            power(&b, false),
        ]
    };
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for v in run() {
                uncertain(&v);
            }
        },
    );
    assert!(denied.result.is_err());
    assert!(run().iter().all(Vec::is_empty));
}

/// Anchoring one piece leaves the other piece of a disjoint zone orphaned.
#[test]
fn connectivity_zone_anchor_is_local_to_material() {
    let mut b = board(vec![divided_zone(), square("SIG", -2)]);
    let run = |b: &BoardModel| orphaned_zone_readiness(b, &[], &Scalar::zero());
    let v = run(&b);
    ordinary(&v, 1, "orphaned-zone-readiness");
    assert_eq!(v[0].locations, [[2., 0.]]);
    b.copper.push(square("SIG", 2));
    assert!(run(&b).is_empty());
    let mut empty = divided_zone();
    empty.region = crate::geometry::empty_profile(None);
    assert!(run(&board(vec![empty])).is_empty());
}

/// One proved anchor or guard settles the query after an earlier failure.
#[test]
fn connectivity_alternative_anchors() {
    let mut zone = square("SIG", 0);
    zone.kind = CopperKind::Zone;
    let mut b = board(vec![zone, damaged(square("SIG", 1))]);
    uncertain(&orphaned_zone_readiness(&b, &[], &Scalar::one()));
    b.copper.push(square("SIG", 2));
    assert!(orphaned_zone_readiness(&b, &[], &Scalar::one()).is_empty());
}

/// A decided ground contact suffices even when a separate ground region failed.
#[test]
fn connectivity_alternative_guards() {
    let mut b = board(vec![square("USB_D+", 0), damaged(square("GND", 1))]);
    uncertain(&differential_pair_return_readiness(&b, &[], &Scalar::one()));
    b.copper.push(square("GND", 2));
    assert!(differential_pair_return_readiness(&b, &[], &Scalar::one()).is_empty());
}

/// A single unreportable marker cannot suppress the other two sources.
#[test]
fn connectivity_guard_and_zone_markers() {
    let mut b = board(vec![
        square("USB_D+", -2),
        square("USB_D+", 0),
        square("USB_D+", 2),
    ]);
    b.copper[1].location[0] = scalar("1e400");
    retained(
        &differential_pair_return_readiness(&b, &[], &Scalar::zero()),
        "differential-pair-return-readiness",
    );
    for f in &mut b.copper {
        f.kind = CopperKind::Zone;
    }
    retained(
        &orphaned_zone_readiness(&b, &[], &Scalar::zero()),
        "orphaned-zone-readiness",
    );
}

/// A cached decomposition must still respect denial. A new review must
/// recover the same island count and markers after the failed attempt.
#[test]
fn connectivity_warm_replay_after_denial() {
    let b = board(vec![divided_zone()]);
    let expected = islands(&b);
    ordinary(&expected, 1, "same-net-island-readiness");
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            uncertain(&islands(&b));
        },
    );
    assert!(denied.result.is_err());
    assert_eq!(
        serde_json::to_value(islands(&b)).unwrap(),
        serde_json::to_value(expected).unwrap()
    );
}
