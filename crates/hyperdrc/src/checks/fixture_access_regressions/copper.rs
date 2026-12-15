//! Exercise public placement and spacing reviews through native board data.

mod continuity;

use super::*;
use crate::Check;

/// Each directed source has one eligible, differently named neighbor.
const PAIRS: [(Check, &str, &str); 7] = [
    (Check::RfKeepoutReadiness, "RF", "GPIO"),
    (Check::AntennaCopperKeepoutReadiness, "ANT", "GND"),
    (Check::VoltageClearanceReadiness, "HV", "GPIO"),
    (Check::ProtectiveEarthSpacingReadiness, "HV", "PE"),
    (Check::SurgeProtectionKeepoutReadiness, "MOV", "GPIO"),
    (Check::SensitiveNetSpacingReadiness, "ADC", "PWM"),
    (Check::MixedSignalPartitionReadiness, "ADC", "GPIO"),
];

/// Use unit spacing and guard radii across all selected layers.
fn pair(check: Check, b: &BoardModel, area: &Scalar) -> Vec<Violation> {
    let one = Scalar::one();
    match check {
        Check::RfKeepoutReadiness => rf_keepout_readiness(b, &one, &[], area),
        Check::AntennaCopperKeepoutReadiness => {
            antenna_copper_keepout_readiness(b, &[], &one, area)
        }
        Check::VoltageClearanceReadiness => voltage_clearance_readiness(b, &one, &[], area),
        Check::ProtectiveEarthSpacingReadiness => {
            protective_earth_spacing_readiness(b, &[], &one, area)
        }
        Check::SurgeProtectionKeepoutReadiness => {
            surge_protection_keepout_readiness(b, &[], &one, area)
        }
        Check::SensitiveNetSpacingReadiness => sensitive_net_spacing_readiness(b, &one, &[], area),
        Check::MixedSignalPartitionReadiness => {
            mixed_signal_partition_readiness(b, &[], &one, &one, area)
        }
        _ => unreachable!(),
    }
}

/// Place a unit square with its anchor at the center.
fn square(net: &str, x: i32) -> CopperFeature {
    let mut f = feature(CopperKind::Segment, net, "F.Cu", x.into());
    f.region = rectangle(f64::from(x), 1.0);
    f
}

/// Keep scheduling bounds intact but require failure on exact consumption.
fn damaged(mut f: CopperFeature) -> CopperFeature {
    f.region = f.region.with_exact_construction_error("damaged copper");
    f
}

/// Preserve independent overlap and exact boundary hits around one bad pair.
#[test]
fn copper_independent_pairs() {
    for (check, source, neighbor) in PAIRS {
        let mut first = square(neighbor, 1);
        first.location[0] = scalar("1e400");
        let mut bad_marker = square(neighbor, -2);
        bad_marker.location[0] = scalar("1e400");
        for bad in [damaged(square(neighbor, -1)), bad_marker] {
            let b = board(vec![
                square(source, 0),
                first.clone(),
                bad,
                square(neighbor, 2),
            ]);
            let v = pair(check, &b, &Scalar::zero());
            assert_eq!(v.len(), 3, "{check:?} {v:?}");
            ordinary(&v[..1], 1, &check.slug());
            assert_eq!(v[0].polygons.len(), 1);
            assert!(v[0].locations.is_empty());
            uncertain(&v[1..2]);
            ordinary(&v[2..], 1, &check.slug());
            assert_eq!(v[2].locations, [[0., 0.], [2., 0.]]);
        }
    }
}

/// Filtering a unit overlap at exactly unit area still requires the gap review.
#[test]
fn copper_filtered_overlap_keeps_boundary_witness() {
    for (check, source, neighbor) in PAIRS {
        let b = board(vec![square(source, 0), square(neighbor, 1)]);
        let v = pair(check, &b, &Scalar::one());
        ordinary(&v, 1, &check.slug());
        assert!(v[0].polygons.is_empty());
        assert_eq!(v[0].locations, [[0., 0.], [1., 0.]]);
    }
}

/// Use the same radius for selected center and boundary reviews.
fn proximity(check: Check, b: &BoardModel, r: &Scalar) -> Vec<Violation> {
    match check {
        Check::RfViaFenceReadiness => rf_via_fence_readiness(b, &[], r),
        Check::EsdProtectionReadiness => esd_protection_readiness(b, &[], &Scalar::one(), r),
        Check::EsdReturnPathReadiness => esd_return_path_readiness(b, &[], r),
        Check::SensitiveReturnReadiness => sensitive_return_readiness(b, &[], r),
        Check::ReturnPathProximityReadiness => return_path_proximity_readiness(b, &[], r),
        Check::HighVoltageEdgeReadiness => high_voltage_edge_readiness(b, &[], r, &Scalar::zero()),
        Check::SplitPlaneCrossingReadiness => {
            split_plane_crossing_readiness(b, &[], r, &Scalar::zero())
        }
        _ => unreachable!(),
    }
}

/// A refused comparison at equality cannot establish an absent protector.
/// A second, certified center suffices despite the inconclusive first one.
#[test]
fn esd_refused_radius_and_alternative() {
    for (check, net) in [
        (Check::EsdProtectionReadiness, "USB"),
        (Check::EsdReturnPathReadiness, "TVS"),
    ] {
        let mut b = board(vec![square(net, 0), square("GND", 1)]);
        b.board_outline = Some(rectangle(0., 2.));
        assert!(proximity(check, &b, &Scalar::one()).is_empty());
        let r = Scalar::one() + unknown_zero();
        uncertain(
            &hypercurve::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, || {
                proximity(check, &b, &r)
            })
            .certified()
            .unwrap(),
        );
        b.copper.push(square("GND", 0));
        assert!(proximity(check, &b, &r).is_empty());
    }
}

/// Index the tested anchors even when the authored shapes are far apart.
#[test]
fn esd_displaced_and_unprojectable_anchors() {
    for (check, net) in [
        (Check::EsdProtectionReadiness, "USB"),
        (Check::EsdReturnPathReadiness, "TVS"),
    ] {
        let mut b = board(vec![square(net, 0), square("GND", 100)]);
        b.board_outline = Some(rectangle(0., 2.));
        for x in [Scalar::zero(), scalar("1e400")] {
            b.copper[0].location[0] = x.clone();
            b.copper[1].location[0] = x + Scalar::one();
            assert!(proximity(check, &b, &Scalar::one()).is_empty());
        }
    }
}

/// Sources requiring individual finite markers on an unprotected board.
const SOURCES: [(Check, &str); 5] = [
    (Check::RfViaFenceReadiness, "RF"),
    (Check::EsdProtectionReadiness, "USB"),
    (Check::EsdReturnPathReadiness, "TVS"),
    (Check::SensitiveReturnReadiness, "ADC"),
    (Check::ReturnPathProximityReadiness, "USB"),
];

/// An unprojectable middle warning must leave both adjacent findings intact.
#[test]
fn copper_independent_markers() {
    for (check, net) in SOURCES {
        let mut b = board(vec![square(net, -1), square(net, 0), square(net, 1)]);
        b.board_outline = Some(rectangle(0., 2.));
        b.copper[1].location[0] = scalar("1e400");
        let v = proximity(check, &b, &Scalar::one());
        assert_eq!(v.len(), 3, "{check:?} {v:?}");
        ordinary(&v[..1], 1, &check.slug());
        uncertain(&v[1..2]);
        ordinary(&v[2..], 1, &check.slug());
        assert_eq!(v[0].locations, [[-1., 0.]]);
        assert_eq!(v[2].locations, [[1., 0.]]);
    }
}

/// The shared denial takes precedence even when no candidates exist.
#[test]
fn copper_empty_denial_and_retry() {
    let b = board(vec![]);
    let all = || {
        PAIRS
            .into_iter()
            .map(|(check, _, _)| pair(check, &b, &Scalar::zero()))
            .chain(
                SOURCES
                    .into_iter()
                    .map(|(check, _)| check)
                    .chain([
                        Check::HighVoltageEdgeReadiness,
                        Check::SplitPlaneCrossingReadiness,
                    ])
                    .map(|check| proximity(check, &b, &Scalar::one())),
            )
    };
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for v in all() {
                uncertain(&v);
            }
        },
    );
    assert!(denied.result.is_err());
    assert!(all().all(|v| v.is_empty()));
}

/// A failed source expansion affects its own neighbors only.
#[test]
fn copper_source_failure_and_retry() {
    for (check, source, neighbor) in PAIRS {
        let b = board(vec![
            square(source, 0),
            square(neighbor, 1),
            damaged(square(source, 10)),
            square(neighbor, 11),
            square(source, 20),
            square(neighbor, 21),
        ]);
        let v = pair(check, &b, &Scalar::zero());
        assert_eq!(v.len(), 3, "{check:?} {v:?}");
        ordinary(&v[..1], 1, &check.slug());
        uncertain(&v[1..2]);
        ordinary(&v[2..], 1, &check.slug());
    }
}

/// Two independent edge intrusions remain actionable around a failed shape.
#[test]
fn copper_edge_failures() {
    let mut b = board(vec![
        square("HV", -2),
        damaged(square("HV", 2)),
        square("HV", 2),
    ]);
    b.board_outline = Some(rectangle(0., 5.));
    let check = Check::HighVoltageEdgeReadiness;
    let v = proximity(check, &b, &Scalar::one());
    assert_eq!(v.len(), 3, "{v:?}");
    ordinary(&v[..1], 1, &check.slug());
    uncertain(&v[1..2]);
    ordinary(&v[2..], 1, &check.slug());
}

/// One proved ground suffices even when an earlier candidate is unusable.
#[test]
fn copper_guard_alternatives() {
    for (check, net) in [
        (Check::SensitiveReturnReadiness, "ADC"),
        (Check::ReturnPathProximityReadiness, "USB"),
        (Check::MixedSignalPartitionReadiness, "ADC"),
    ] {
        let mut b = board(vec![
            square(net, 0),
            damaged(square("GND", 1)),
            square("GPIO", -1),
        ]);
        let run = |b: &BoardModel| {
            if check == Check::MixedSignalPartitionReadiness {
                pair(check, b, &Scalar::zero())
            } else {
                proximity(check, b, &Scalar::one())
            }
        };
        uncertain(&run(&b));
        b.copper.push(square("GND", 2));
        assert!(run(&b).is_empty(), "{check:?}");
    }
}

/// Span two ground squares with an uncovered unit gap under a half-unit trace.
fn split(layer: &str) -> Vec<CopperFeature> {
    let mut trace = square("USB", 0);
    trace.layer = layer.into();
    trace.region = polygons_to_profile(vec![rect_polygon([0., 0.], [4., 0.5], 0.)], None);
    let zone = |x: f64| {
        let mut f = feature(CopperKind::Zone, "GND", layer, Scalar::zero());
        f.region = rectangle(x, 1.5);
        f
    };
    vec![trace, zone(-1.25), zone(1.25)]
}

/// A distant native circle needs no polygon report to exclude it.
#[test]
fn copper_native_split() {
    let mut b = board(split("F.Cu"));
    let check = Check::SplitPlaneCrossingReadiness;
    let run = |b: &BoardModel| proximity(check, b, &scalar("0.1"));
    let expected = run(&b);
    ordinary(&expected, 1, &check.slug());
    assert_eq!(expected[0].polygons.len(), 1);
    assert!(split_plane_crossing_readiness(&b, &[], &scalar("0.1"), &scalar("0.5")).is_empty());
    let mut remote = feature(CopperKind::Zone, "GND", "F.Cu", scalar("1e400"));
    remote.region = crate::PcbRegion::new(
        crate::geometry::circle_region(&remote.location, &Scalar::one()).unwrap(),
        None,
    );
    b.copper.push(remote);
    let actual = run(&b);
    ordinary(&actual, 1, &check.slug());
    assert_eq!(actual[0].evidence_id, expected[0].evidence_id);
}

/// An unknown zone could fill the apparent gap on its own layer.
#[test]
fn copper_native_incomplete_zone_set() {
    let mut b = board(split("F.Cu"));
    b.copper.push(damaged(feature(
        CopperKind::Zone,
        "GND",
        "F.Cu",
        Scalar::zero(),
    )));
    b.copper.extend(split("B.Cu"));
    let check = Check::SplitPlaneCrossingReadiness;
    let v = proximity(check, &b, &scalar("0.1"));
    assert_eq!(v.len(), 2, "{v:?}");
    uncertain(&v[..1]);
    ordinary(&v[1..], 1, &check.slug());
    assert_eq!(v[1].layers[0], "B.Cu");
}

/// Preserve direction for radiators and collapse symmetric RF and HV pairs.
/// Neither identical labels nor other-layer conductors form review pairs.
#[test]
fn copper_direction_and_identity() {
    for (check, net, hits) in [
        (Check::RfKeepoutReadiness, "RF", 1),
        (Check::AntennaCopperKeepoutReadiness, "ANT", 2),
        (Check::VoltageClearanceReadiness, "HV", 1),
    ] {
        let mut b = board(vec![square(net, 0), square(net, 1)]);
        assert!(pair(check, &b, &Scalar::zero()).is_empty());
        b.copper[1].net = Some(format!("{net}_2"));
        ordinary(&pair(check, &b, &Scalar::zero()), hits, &check.slug());
        b.copper[1].layer = "B.Cu".into();
        assert!(pair(check, &b, &Scalar::zero()).is_empty());
    }
}

/// Disable only on a proved nonpositive antenna limit.
#[test]
fn copper_antenna_disable_requires_a_decision() {
    let b = board(vec![square("ANT", 0), square("GND", 0)]);
    for r in [Scalar::zero(), -Scalar::one()] {
        assert!(antenna_copper_keepout_readiness(&b, &[], &r, &Scalar::zero()).is_empty());
    }
    uncertain(&antenna_copper_keepout_readiness(
        &b,
        &[],
        &unknown_zero(),
        &Scalar::zero(),
    ));
}

/// A ground-like source cannot provide its own ESD protection or return.
#[test]
fn copper_esd_distinct_anchors() {
    for (check, net) in [
        (Check::EsdProtectionReadiness, "USB_GND"),
        (Check::EsdReturnPathReadiness, "TVS_GND"),
    ] {
        let mut b = board(vec![square(net, 0)]);
        b.board_outline = Some(rectangle(0., 2.));
        ordinary(&proximity(check, &b, &Scalar::zero()), 1, &check.slug());
        b.copper.push(square("GND", 0));
        assert!(proximity(check, &b, &Scalar::zero()).is_empty());
        ordinary(&proximity(check, &b, &(-Scalar::one())), 1, &check.slug());
    }
}

/// Force an undecided unit-area filter inside the dense-pad overlap
/// callback between two sub-unit reports with valid clearance markers.
#[test]
fn dense_overlap_failure_stays_with_its_via() {
    let mut copper = (0..16)
        .map(|i| {
            let mut pad = feature(CopperKind::Pad, "PAD", "F.Cu", Scalar::from(i));
            pad.region = rectangle(f64::from(i) * 4., 1.);
            pad
        })
        .collect::<Vec<_>>();
    for x in [-1, 0, 1] {
        let mut via = square("VIA", x);
        via.kind = CopperKind::Via;
        copper.push(via);
    }
    let b = board(copper);
    let run = |area: &Scalar| {
        dense_pad_via_spacing_readiness(
            &b,
            &[],
            &Scalar::from(2),
            &Scalar::from(10),
            &scalar("0.1"),
            area,
        )
    };
    let v = run(&(Scalar::one() + unknown_zero()));
    assert_eq!(v.len(), 3, "{v:?}");
    uncertain(&v[1..2]);
    assert_eq!(v[1].layers, [b.source.as_str()]);
    assert!(
        v[1].message
            .as_deref()
            .unwrap()
            .contains("scalar-comparison")
    );
    for i in [0, 2] {
        assert_eq!(v[i].check, "dense-pad-via-spacing-readiness");
        assert!(v[i].polygons.is_empty());
        assert_eq!(v[i].locations[1], [i as f64 - 1., 0.]);
    }
    ordinary(&run(&Scalar::one()), 3, "dense-pad-via-spacing-readiness");
}

/// Keep the retained scalar in the warning even below six decimal places.
/// Rounding this positive radius to zero would misstate the review.
#[test]
fn copper_threshold_text_retains_small_limits() {
    let r = scalar("0.0000001");
    let b = board(vec![square("RF", 0)]);
    let v = rf_via_fence_readiness(&b, &[], &r);
    ordinary(&v, 1, "rf-via-fence-readiness");
    assert!(
        v[0].message
            .as_deref()
            .unwrap()
            .contains(&format!("within {r};"))
    );
    for (check, source, neighbor) in PAIRS {
        let v = pair(
            check,
            &board(vec![square(source, 0), square(neighbor, 1)]),
            &Scalar::zero(),
        );
        ordinary(&v, 1, &check.slug());
        assert!(v[0].message.as_deref().unwrap().contains(" 1"));
        assert!(!v[0].message.as_deref().unwrap().contains("1.000000"));
    }
}
