//! Native fixture and thermal checks with independent anchors and report limits.

mod copper;

use super::*;
use crate::geometry::{polygons_to_profile, rect_polygon};
use crate::ipc356::{Ipc356AccessSide, Ipc356FeatureType, Ipc356Point, Ipc356Soldermask};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::scalar::scalar;

/// Center a square on the X axis with the specified side length.
fn rectangle(x: f64, width: f64) -> crate::PcbRegion {
    polygons_to_profile(vec![rect_polygon([x, 0.0], [width, width], 0.0)], None)
}
/// Set the native anchor independently of the half-unit square at the origin.
fn feature(kind: CopperKind, net: &str, layer: &str, x: Scalar) -> CopperFeature {
    CopperFeature {
        kind,
        net: Some(net.into()),
        layer: layer.into(),
        location: [x, Scalar::zero()],
        region: rectangle(0.0, 0.5),
    }
}
/// Omit outline and drill evidence unless a test adds it explicitly.
fn board(copper: Vec<CopperFeature>) -> BoardModel {
    BoardModel {
        source: "native fixture access".into(),
        copper,
        drills: vec![],
        board_outline: None,
        panel_features: None,
    }
}
/// Create an open top-side unit probe on VCC at the supplied X coordinate.
fn point(x: Scalar) -> Ipc356Point {
    Ipc356Point {
        net: "VCC".into(),
        reference: None,
        pin: None,
        location: [x, Scalar::zero()],
        diameter: Some(Scalar::one()),
        access_side: Some(Ipc356AccessSide::Top),
        feature_type: Some(Ipc356FeatureType::Smd),
        soldermask: Some(Ipc356Soldermask::Open),
    }
}
/// Force a refused sign for an identity whose exact value is zero.
fn unknown_zero() -> Scalar {
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    crate::test_support::terminal_zero(&sine * &sine + &cosine * &cosine - Scalar::one())
}
/// Require a single blocking uncertainty with no nonfinite marker.
fn uncertain(findings: &[Violation]) {
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(findings[0].check, "geometry-uncertainty", "{findings:?}");
    assert!(
        findings[0]
            .locations
            .iter()
            .flatten()
            .all(|x| x.is_finite())
    );
}
/// Check the exact ordinary warning count, rule names and finite markers.
fn ordinary(findings: &[Violation], count: usize, check: &str) {
    assert_eq!(findings.len(), count, "{findings:?}");
    assert!(findings.iter().all(|v| v.check == check));
    assert!(
        findings
            .iter()
            .flat_map(|v| &v.locations)
            .flatten()
            .all(|x| x.is_finite())
    );
}
/// Pair a VCC pad and zone with independently chosen anchors.
fn thermal_board(center: Scalar, zone: Scalar) -> BoardModel {
    board(vec![
        feature(CopperKind::Pad, "VCC", "F.Cu", center),
        feature(CopperKind::Zone, "VCC", "F.Cu", zone),
    ])
}
/// Use unit edge clearance and the supplied probe and gap limits.
fn access(
    board: &BoardModel,
    points: &[Ipc356Point],
    diameter: &Scalar,
    spacing: &Scalar,
) -> Vec<Violation> {
    testpoint_accessibility_readiness(board, points, diameter, spacing, &Scalar::one())
}
/// Check one probe against every layer with a zero report area threshold.
fn clearance(
    board: &BoardModel,
    point: Ipc356Point,
    diameter: &Scalar,
    spacing: &Scalar,
) -> Vec<Violation> {
    testpoint_copper_clearance_readiness(board, &[point], &[], diameter, spacing, &Scalar::zero())
}

#[test]
/// Require no finite markers for a distant translated pad and zone match.
fn thermal_huge_centers_need_no_projection_for_a_match() {
    let huge = scalar("1e400");
    assert!(
        thermal_copper_area_readiness(
            &thermal_board(huge.clone(), huge + Scalar::one()),
            &[],
            &Scalar::one()
        )
        .is_empty()
    );
}
#[test]
/// A radius beyond binary64 range still reaches the zone.
fn thermal_huge_radius_is_native() {
    assert!(
        thermal_copper_area_readiness(&thermal_board(0.into(), 1.into()), &[], &scalar("1e400"))
            .is_empty()
    );
}
#[test]
/// An unresolved equality cannot prove missing thermal support.
fn thermal_unknown_radius_cannot_become_absence() {
    uncertain(&thermal_copper_area_readiness(
        &thermal_board(0.into(), 1.into()),
        &[],
        &(Scalar::one() + unknown_zero()),
    ));
}
#[test]
/// Reject an unrepresentable marker for a missing zone.
fn thermal_required_marker_failure_is_typed() {
    let board = board(vec![feature(
        CopperKind::Pad,
        "VCC",
        "F.Cu",
        scalar("1e400"),
    )]);
    uncertain(&thermal_copper_area_readiness(&board, &[], &Scalar::one()));
}
#[test]
/// A matching net name needs no projection of its copper marker.
fn coverage_does_not_project_covered_nets() {
    let board = board(vec![feature(
        CopperKind::Pad,
        "VCC",
        "F.Cu",
        scalar("1e400"),
    )]);
    assert!(testpoint_coverage_readiness(&board, &[point(0.into())], &[]).is_empty());
}
#[test]
/// Reject an unrepresentable required marker on an uncovered net.
fn coverage_required_marker_failure_is_typed() {
    let board = board(vec![feature(
        CopperKind::Pad,
        "VCC",
        "F.Cu",
        scalar("1e400"),
    )]);
    uncertain(&testpoint_coverage_readiness(&board, &[], &[]));
}
#[test]
/// The fourth marker is outside the report sample for one net.
fn coverage_projects_only_the_three_reported_markers() {
    let mut features = (0..3)
        .map(|x| feature(CopperKind::Pad, "VCC", "F.Cu", Scalar::from(x)))
        .collect::<Vec<_>>();
    features.push(feature(CopperKind::Pad, "VCC", "F.Cu", scalar("1e400")));
    let findings = testpoint_coverage_readiness(&board(features), &[], &[]);
    ordinary(&findings, 1, "testpoint-coverage-readiness");
    assert_eq!(findings[0].locations, [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]);
}
#[test]
/// A native top-side match can be certified outside report range.
fn access_huge_centers_can_prove_expected_side() {
    let huge = scalar("1e400");
    let board = board(vec![feature(CopperKind::Pad, "VCC", "F.Cu", huge.clone())]);
    assert!(access(&board, &[point(huge)], &Scalar::one(), &Scalar::one()).is_empty());
}
#[test]
/// A covered probe needs a finite marker to report its mask status.
fn access_metadata_marker_cannot_contain_nan() {
    let mut point = point(scalar("1e400"));
    point.soldermask = Some(Ipc356Soldermask::Covered);
    uncertain(&access(
        &board(vec![]),
        &[point],
        &Scalar::one(),
        &Scalar::one(),
    ));
}
#[test]
/// An unresolved diameter tie cannot pass as adequate.
fn access_unknown_minimum_diameter_cannot_pass() {
    uncertain(&access(
        &board(vec![]),
        &[point(0.into())],
        &(Scalar::one() + unknown_zero()),
        &Scalar::one(),
    ));
}
#[test]
/// An unresolved opposite-side proximity cannot silently pass.
fn access_unknown_side_match_cannot_disappear() {
    let board = board(vec![feature(CopperKind::Pad, "VCC", "B.Cu", scalar("1.5"))]);
    uncertain(&access(
        &board,
        &[point(0.into())],
        &Scalar::one(),
        &(Scalar::one() + unknown_zero()),
    ));
}
#[test]
/// A possible top-side match prevents a bottom-only claim.
fn access_unknown_expected_side_cannot_prove_a_mismatch() {
    let board = board(vec![
        feature(
            CopperKind::Pad,
            "VCC",
            "F.Cu",
            scalar("1.5") + unknown_zero(),
        ),
        feature(CopperKind::Pad, "VCC", "B.Cu", Scalar::zero()),
    ]);
    uncertain(&access(
        &board,
        &[point(0.into())],
        &Scalar::one(),
        &Scalar::one(),
    ));
}
#[test]
/// A refused gap threshold yields uncertainty alone.
fn access_unknown_spacing_cannot_become_a_finding() {
    uncertain(&access(
        &board(vec![]),
        &[point(0.into()), point(2.into())],
        &Scalar::one(),
        &(Scalar::one() + unknown_zero()),
    ));
}
#[test]
/// A refused separation at equality cannot establish a spacing warning.
fn access_unknown_point_distance_cannot_become_a_finding() {
    uncertain(&access(
        &board(vec![]),
        &[point(0.into()), point(Scalar::from(2) + unknown_zero())],
        &Scalar::one(),
        &Scalar::one(),
    ));
}
#[test]
/// Overlapping enormous probes still produce the signed gap finding.
fn access_huge_diameters_are_not_dropped_from_spacing() {
    let mut points = [point(0.into()), point(0.into())];
    for point in &mut points {
        point.diameter = Some(scalar("1e400"));
    }
    ordinary(
        &access(&board(vec![]), &points, &Scalar::one(), &Scalar::one()),
        1,
        "testpoint-accessibility-readiness",
    );
}
#[test]
/// Reject a gap warning with unrepresentable markers.
fn access_spacing_markers_cannot_contain_nan() {
    let huge = scalar("1e400");
    uncertain(&access(
        &board(vec![]),
        &[point(huge.clone()), point(huge + Scalar::one())],
        &Scalar::one(),
        &Scalar::one(),
    ));
}
#[test]
/// A negative supplied size fails even for one probe without an outline.
fn access_negative_probe_diameter_is_typed() {
    let mut point = point(0.into());
    point.diameter = Some(Scalar::from(-1));
    uncertain(&access(
        &board(vec![]),
        &[point],
        &Scalar::zero(),
        &Scalar::one(),
    ));
}
#[test]
/// Far copper can be excluded even when its authored marker is unreportable.
fn copper_unused_authored_marker_does_not_control_candidates() {
    let mut feature = feature(CopperKind::Pad, "OTHER", "F.Cu", scalar("1e400"));
    feature.region = rectangle(100.0, 1.0);
    assert!(
        clearance(
            &board(vec![feature]),
            point(0.into()),
            &Scalar::one(),
            &Scalar::one()
        )
        .is_empty()
    );
}
#[test]
/// A confirmed copper hit needs both finite report locations.
fn copper_required_marker_failure_is_typed() {
    let feature = feature(CopperKind::Pad, "OTHER", "F.Cu", scalar("1e400"));
    uncertain(&clearance(
        &board(vec![feature]),
        point(0.into()),
        &Scalar::one(),
        &Scalar::one(),
    ));
}
#[test]
/// A superrange clearance still reaches a finite neighbor.
fn copper_huge_keepout_radius_is_native() {
    let mut feature = feature(CopperKind::Pad, "OTHER", "F.Cu", 2.into());
    feature.region = rectangle(2.0, 1.0);
    ordinary(
        &clearance(
            &board(vec![feature]),
            point(0.into()),
            &Scalar::one(),
            &scalar("1e400"),
        ),
        1,
        "testpoint-copper-clearance-readiness",
    );
}
#[test]
/// Refusing the exact keepout comparison precludes claiming an intrusion.
fn copper_unknown_keepout_cannot_also_emit_a_hit() {
    let mut feature = feature(CopperKind::Pad, "OTHER", "F.Cu", 2.into());
    feature.region = rectangle(2.0, 1.0);
    uncertain(&clearance(
        &board(vec![feature]),
        point(0.into()),
        &Scalar::one(),
        &(Scalar::one() + unknown_zero()),
    ));
}
#[test]
/// A negative diameter cannot determine a required keepout.
fn copper_negative_probe_diameter_is_typed() {
    let feature = feature(CopperKind::Pad, "OTHER", "F.Cu", 0.into());
    let mut point = point(0.into());
    point.diameter = Some(Scalar::from(-1));
    uncertain(&clearance(
        &board(vec![feature]),
        point,
        &Scalar::one(),
        &Scalar::one(),
    ));
}
#[test]
/// Exclude a distant shape without deciding which radius is larger.
fn copper_predicate_does_not_need_a_diameter_maximum_order() {
    let mut feature = feature(CopperKind::Pad, "OTHER", "F.Cu", 2.into());
    feature.region = rectangle(2.0, 1.0);
    let mut point = point(0.into());
    point.diameter = Some(Scalar::one() + unknown_zero());
    assert!(
        clearance(
            &board(vec![feature]),
            point,
            &Scalar::one(),
            &scalar("0.75")
        )
        .is_empty()
    );
}
#[test]
/// Separate a missing zone, a clear probe pair and a probe spacing shortfall.
fn finite_fixture_checks_distinguish_findings_from_passes() {
    ordinary(
        &thermal_copper_area_readiness(&thermal_board(0.into(), 3.into()), &[], &Scalar::one()),
        1,
        "thermal-copper-area-readiness",
    );
    assert!(
        access(
            &board(vec![]),
            &[point(0.into()), point(3.into())],
            &Scalar::one(),
            &Scalar::one()
        )
        .is_empty()
    );
    ordinary(
        &access(
            &board(vec![]),
            &[point(0.into()), point(1.into())],
            &Scalar::one(),
            &Scalar::one(),
        ),
        1,
        "testpoint-accessibility-readiness",
    );
}

mod certification;

/// Projection of one net's marker cannot hide missing coverage for
/// either adjacent net in the sorted report.
#[test]
fn fixture_independent_missing_nets_survive_marker_failure() {
    let board = board(vec![
        feature(CopperKind::Pad, "VCC", "F.Cu", 2.into()),
        feature(CopperKind::Pad, "RESET", "F.Cu", scalar("1e400")),
        feature(CopperKind::Pad, "GND", "F.Cu", 0.into()),
    ]);
    let findings = testpoint_coverage_readiness(&board, &[], &[]);
    assert_eq!(findings.len(), 3, "{findings:?}");
    assert_eq!(findings[0].layers, ["GND"]);
    uncertain(&findings[1..2]);
    assert_eq!(findings[1].layers, [board.source]);
    assert_eq!(findings[2].layers, ["VCC"]);
}

/// A failed shape and a failed marker are distinct from both
/// independently certified copper intrusions around one probe.
#[test]
fn fixture_independent_copper_keeps_both_neighbors() {
    let mut bad = feature(CopperKind::Pad, "OTHER", "F.Cu", 3.into());
    bad.region = bad.region.with_exact_construction_error("damaged copper");
    let board = board(vec![
        feature(CopperKind::Pad, "A", "F.Cu", 1.into()),
        bad,
        feature(CopperKind::Pad, "B", "F.Cu", scalar("1e400")),
        feature(CopperKind::Pad, "C", "B.Cu", 2.into()),
    ]);
    let findings = clearance(&board, point(0.into()), &Scalar::one(), &Scalar::zero());
    assert_eq!(findings.len(), 4, "{findings:?}");
    uncertain(&findings[1..2]);
    uncertain(&findings[2..3]);
    assert!(
        findings[1]
            .message
            .as_ref()
            .unwrap()
            .contains("damaged copper")
    );
    for (i, x) in [(0, 1.0), (3, 2.0)] {
        assert_eq!(findings[i].check, "testpoint-copper-clearance-readiness");
        assert_eq!(findings[i].locations, [[0.0, 0.0], [x, 0.0]]);
    }
}

/// A bad diameter blocks its dependent spacing pairs. The mask flag
/// and the valid pair on either side of the record remain reportable.
#[test]
fn fixture_independent_access_retains_metadata_and_spacing() {
    let mut invalid = point(0.into());
    invalid.diameter = Some((-1).into());
    invalid.soldermask = Some(Ipc356Soldermask::Covered);
    let points = [point(0.into()), invalid, point(1.into())];
    let findings = access(&board(vec![]), &points, &Scalar::one(), &Scalar::one());
    assert_eq!(findings.len(), 3, "{findings:?}");
    assert!(
        findings[0]
            .message
            .as_ref()
            .unwrap()
            .contains("soldermask-covered")
    );
    uncertain(&findings[1..2]);
    assert_eq!(findings[2].locations, [[0.0, 0.0], [1.0, 0.0]]);
}

/// A refused pair on the strict gap threshold must not suppress
/// the subsequent finite shortfall in a different part of the board.
#[test]
fn fixture_independent_spacing_after_unknown_gap() {
    let points = [
        point(0.into()),
        point(Scalar::from(2) + unknown_zero()),
        point(10.into()),
        point(11.into()),
    ];
    let findings = access(&board(vec![]), &points, &Scalar::one(), &Scalar::one());
    assert_eq!(findings.len(), 2, "{findings:?}");
    uncertain(&findings[..1]);
    assert_eq!(findings[1].locations, [[10.0, 0.0], [11.0, 0.0]]);
}

/// An unresolved opposite-side match cannot hide a certified edge
/// violation on the same probe.
#[test]
fn fixture_independent_edge_after_unknown_side() {
    let mut board = board(vec![feature(
        CopperKind::Pad,
        "VCC",
        "B.Cu",
        scalar("1.5") + unknown_zero(),
    )]);
    board.board_outline = Some(rectangle(0.0, 2.0));
    let findings = access(&board, &[point(0.into())], &Scalar::one(), &Scalar::one());
    assert_eq!(findings.len(), 2, "{findings:?}");
    uncertain(&findings[..1]);
    assert!(findings[1].message.as_ref().unwrap().contains("board edge"));
}

/// Probe spacing uses the supplied diameters even when the configured
/// minimum cannot be used for the outline or side screens.
#[test]
fn fixture_independent_spacing_uses_declared_sizes_after_invalid_minimum() {
    let points = [point(0.into()), point(1.into())];
    let findings = access(&board(vec![]), &points, &Scalar::from(-1), &Scalar::one());
    assert_eq!(findings.len(), 2, "{findings:?}");
    uncertain(&findings[..1]);
    assert_eq!(findings[1].locations, [[0.0, 0.0], [1.0, 0.0]]);
}

/// A rejected probe diameter does not block another probe's independent
/// copper hit or produce a warning for the rejected probe.
#[test]
fn fixture_independent_copper_after_negative_diameter() {
    let board = board(vec![feature(CopperKind::Pad, "OTHER", "F.Cu", 0.into())]);
    let mut invalid = point(0.into());
    invalid.diameter = Some((-1).into());
    let points = [invalid, point(scalar("0.5"))];
    let findings = testpoint_copper_clearance_readiness(
        &board,
        &points,
        &[],
        &Scalar::one(),
        &Scalar::zero(),
        &scalar("1e400"),
    );
    assert_eq!(findings.len(), 2, "{findings:?}");
    uncertain(&findings[..1]);
    assert_eq!(findings[1].locations, [[0.5, 0.0], [0.0, 0.0]]);
}
