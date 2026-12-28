//! Native drill scheduling, eligibility, reporting and failure propagation.

use super::drill::{drill_spacing, drill_table_consistency};
use super::mechanical::{castellation_pitch_readiness, mounting_hole_spacing_readiness};
use crate::geometry::{polygons_to_profile, rect_polygon};
use crate::ipc356::Ipc356Point;
use crate::kicad::{BoardModel, DrillFeature};
use crate::scalar::scalar;
use crate::{Scalar, Violation};

/// Build a plated drill without a net, retaining arbitrary native coordinates.
fn drill(x: Scalar, y: Scalar, diameter: Scalar) -> DrillFeature {
    DrillFeature {
        location: [x, y],
        diameter,
        plated: true,
        net: None,
    }
}
/// Place an IPC record on the X axis with an optional drill diameter.
fn point(x: Scalar, diameter: Option<Scalar>) -> Ipc356Point {
    Ipc356Point {
        net: "test".into(),
        reference: None,
        pin: None,
        location: [x, Scalar::zero()],
        diameter,
        access_side: None,
        feature_type: None,
        soldermask: None,
    }
}
/// Attach the supplied holes to a 20 by 20 square board with no copper.
fn board(drills: Vec<DrillFeature>) -> BoardModel {
    BoardModel {
        source: "native drill fixture".into(),
        copper: vec![],
        drills,
        board_outline: Some(polygons_to_profile(
            vec![rect_polygon([10.0, 10.0], [20.0, 20.0], 0.0)],
            None,
        )),
        panel_features: None,
    }
}
/// Use the shared unresolved sine-addition identity after checking a reducible zero.
fn unknown_zero() -> Scalar {
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    crate::test_support::terminal_zero(&sine * &sine + &cosine * &cosine - Scalar::one())
}
/// Require exactly one uncertainty and exclude any simultaneous definite finding.
fn uncertain(findings: &[Violation]) {
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(findings[0].check, "geometry-uncertainty", "{findings:?}");
}
/// Two unit holes separated by an edge gap of exactly one.
fn pair() -> Vec<DrillFeature> {
    vec![
        drill(0.into(), 0.into(), 1.into()),
        drill(2.into(), 0.into(), 1.into()),
    ]
}

/// A remote point beyond binary64 cannot change the later serialized conflict.
#[test]
fn unprojectable_ipc_record_cannot_shift_later_record_identity() {
    let extra = [drill(0.into(), 0.into(), 1.into())];
    let points = [
        point(scalar("1e400"), Some(3.into())),
        point(0.into(), Some(2.into())),
    ];
    let findings = drill_table_consistency(&[], &extra, &points, &scalar("0.1"));
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "drill-table-consistency");
    let isolated = drill_table_consistency(&[], &extra, &points[1..], &scalar("0.1"));
    assert_eq!(
        serde_json::to_value(findings).unwrap(),
        serde_json::to_value(isolated).unwrap()
    );
}

/// Coincident remote holes violate spacing but cannot supply finite markers.
#[test]
fn unprojectable_drill_center_becomes_uncertainty_in_required_report() {
    let drills = [
        drill(scalar("1e400"), 0.into(), 1.into()),
        drill(scalar("1e400"), 0.into(), 1.into()),
    ];
    uncertain(&drill_spacing(&drills, &[], &scalar("0.1")));
}

/// An oversized disk covers the second drill despite the remote center.
#[test]
fn huge_native_diameter_cannot_disappear_from_spacing_candidates() {
    let drills = [
        drill(0.into(), 0.into(), scalar("1e400")),
        drill(10.into(), 0.into(), 1.into()),
    ];
    let findings = drill_spacing(&drills, &[], &scalar("0.1"));
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "drill-spacing");
}

/// Only report centers need finite coordinates when the limit exceeds binary64.
#[test]
fn huge_native_spacing_does_not_require_finite_projection() {
    let findings = drill_spacing(&pair(), &[], &scalar("1e400"));
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "drill-spacing");
}

/// Keep an undecided strict gap comparison visible at the exact threshold.
#[test]
fn unresolved_spacing_cannot_be_a_definite_violation() {
    uncertain(&drill_spacing(
        &pair(),
        &[],
        &(Scalar::one() + unknown_zero()),
    ));
}

/// Require a receipt when the two centers may meet the closed tolerance.
#[test]
fn unresolved_drill_match_cannot_be_silently_skipped() {
    let left = [drill(0.into(), 0.into(), 1.into())];
    let right = [drill(Scalar::one() + unknown_zero(), 0.into(), 3.into())];
    uncertain(&drill_table_consistency(&left, &right, &[], &Scalar::one()));
}

/// Preserve an undecided diameter order after a confirmed center match.
#[test]
fn unresolved_diameter_conflict_cannot_be_silently_skipped() {
    let left = [drill(0.into(), 0.into(), 1.into())];
    let right = [drill(0.into(), 0.into(), Scalar::from(2) + unknown_zero())];
    uncertain(&drill_table_consistency(&left, &right, &[], &Scalar::one()));
}

/// Carry a refused spacing comparison through mounting-hole review.
#[test]
fn unresolved_hardware_spacing_remains_uncertain() {
    let board = board(vec![
        drill(0.into(), 0.into(), 3.into()),
        drill(4.into(), 0.into(), 3.into()),
    ]);
    uncertain(&mounting_hole_spacing_readiness(
        &board,
        &(Scalar::one() + unknown_zero()),
    ));
}

/// Keep uncertain pitch evidence for two plated holes on the edge.
#[test]
fn unresolved_castellation_spacing_remains_uncertain() {
    let board = board(vec![
        drill(0.into(), 0.into(), 3.into()),
        drill(0.into(), 4.into(), 3.into()),
    ]);
    uncertain(&castellation_pitch_readiness(
        &board,
        &(Scalar::one() + unknown_zero()),
    ));
}

/// A single hole at an undecided inset still needs an eligibility receipt.
#[test]
fn unresolved_castellation_membership_remains_uncertain() {
    let board = board(vec![drill(
        scalar("1.5") + unknown_zero(),
        5.into(),
        1.into(),
    )]);
    uncertain(&castellation_pitch_readiness(&board, &Scalar::one()));
}

/// Test equality and a strictly larger limit that rounds to the same binary64 value.
#[test]
fn exact_spacing_boundary_and_nearby_distinct_threshold_are_preserved() {
    assert!(drill_spacing(&pair(), &[], &Scalar::one()).is_empty());
    assert_eq!(
        drill_spacing(&pair(), &[], &scalar("1.0000000000000001")).len(),
        1
    );
}

/// Skip missing diameters before comparing an unresolved center.
#[test]
fn ipc_records_without_diameter_do_not_require_match_certificates() {
    let points = [point(Scalar::one() + unknown_zero(), None)];
    let extra = [drill(0.into(), 0.into(), 1.into())];
    assert!(drill_table_consistency(&[], &extra, &points, &Scalar::one()).is_empty());
}

/// Distinguish refusals in center matching and diameter comparison from a clean board.
#[test]
fn board_ipc_check_preserves_unknown_matches_and_diameter_orders() {
    let board = board(vec![drill(0.into(), 0.into(), 1.into())]);
    for points in [
        vec![point(Scalar::one() + unknown_zero(), Some(3.into()))],
        vec![point(0.into(), Some(Scalar::from(2) + unknown_zero()))],
    ] {
        uncertain(&super::board::ipc356_drill_diameter(
            &board,
            &points,
            &Scalar::one(),
        ));
    }
}

/// Retain a native center match even when its warning cannot be projected.
#[test]
fn board_ipc_check_preserves_unprojectable_matches_until_reporting() {
    let board = board(vec![drill(scalar("1e400"), 0.into(), 1.into())]);
    let points = [point(scalar("1e400"), Some(2.into()))];
    uncertain(&super::board::ipc356_drill_diameter(
        &board,
        &points,
        &scalar("0.1"),
    ));
}

/// Compare scheduled pairs with an exhaustive native gap scan across five limits.
#[test]
fn native_drill_candidates_retain_every_certified_spacing_violation() {
    let root = Scalar::from(2).sqrt().unwrap();
    let drills = vec![
        drill(0.into(), 0.into(), 0.into()),
        drill(scalar("1e-400"), 0.into(), scalar("1e-400")),
        drill(scalar("0.5"), 0.into(), 1.into()),
        drill(root.clone(), root.clone(), root),
        drill(
            scalar("1.0000000000000000001"),
            scalar("0.1"),
            scalar("0.2"),
        ),
        drill(scalar("1e400"), 0.into(), 1.into()),
        drill(scalar("1e400") + Scalar::one(), 0.into(), 1.into()),
        drill(10.into(), 0.into(), scalar("1e400")),
    ];
    for spacing in [
        scalar("-1"),
        Scalar::zero(),
        scalar("0.1"),
        Scalar::one(),
        scalar("1e400"),
    ] {
        let index = super::spatial::DrillSpatialIndex::new(&drills, &spacing).unwrap();
        for (i, left) in drills.iter().enumerate() {
            let candidates = index.later_candidates_within_spacing(i, &spacing).unwrap();
            assert!(candidates.windows(2).all(|pair| pair[0] < pair[1]));
            assert!(candidates.iter().all(|&candidate| candidate > i));
            for (j, right) in drills.iter().enumerate().skip(i + 1) {
                let gap = super::measurements::drill_edge_gap(left, right).unwrap();
                if crate::scalar::try_compare(&gap, &spacing).is_ok_and(|order| order.is_lt()) {
                    assert!(candidates.contains(&j), "lost pair {i}, {j}");
                }
            }
        }
    }
}

/// Check fallback scheduling during exhaustion and successful retry in a fresh scope.
#[test]
fn cold_and_warm_drill_indices_retain_candidates_under_budget_denial() {
    let drills = pair();
    let spacing = Scalar::one();
    let warm = super::spatial::DrillSpatialIndex::new(&drills, &spacing).unwrap();
    let result = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            let cold = super::spatial::DrillSpatialIndex::new(&drills, &spacing).unwrap();
            for index in [&warm, &cold] {
                assert_eq!(
                    index.later_candidates_within_spacing(0, &spacing).unwrap(),
                    vec![1]
                );
            }
            assert!(super::measurements::drill_edge_gap(&drills[0], &drills[1]).is_err());
            uncertain(&drill_spacing(&drills, &[], &spacing));
            uncertain(&drill_table_consistency(&drills, &drills, &[], &spacing));
        },
    );
    assert!(result.result.is_err());
    assert!(drill_spacing(&drills, &[], &spacing).is_empty());
    assert!(drill_table_consistency(&drills, &drills, &[], &spacing).is_empty());
}

/// Vary circle report resolution without changing the serialized pitch finding.
#[test]
fn castellation_selection_uses_native_outline_independent_of_report_samples() {
    let mut board = board(vec![
        drill(9.into(), 0.into(), 1.into()),
        drill(9.into(), 1.into(), 1.into()),
    ]);
    let mut previous = None;
    for samples in [17, 128] {
        board.board_outline = Some(polygons_to_profile(
            vec![crate::geometry::circle_polygon([0.0, 0.0], 10.0, samples)],
            None,
        ));
        let findings = castellation_pitch_readiness(&board, &scalar("0.6"));
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].check, "castellation-pitch-readiness");
        let current = serde_json::to_value(findings).unwrap();
        if let Some(previous) = previous {
            assert_eq!(previous, current);
        }
        previous = Some(current);
    }
}

/// A gap of -1.5 is below -1 and equal to the second threshold.
#[test]
fn negative_spacing_preserves_signed_overlap_semantics() {
    let drills = [
        drill(0.into(), 0.into(), 2.into()),
        drill(scalar("0.5"), 0.into(), 2.into()),
    ];
    assert_eq!(drill_spacing(&drills, &[], &scalar("-1")).len(), 1);
    assert!(drill_spacing(&drills, &[], &scalar("-1.5")).is_empty());
}

/// A negative diameter cannot silently exclude a coincident neighbor.
#[test]
fn invalid_drill_radius_fails_when_required_for_spacing() {
    let drills = [
        drill(0.into(), 0.into(), (-1).into()),
        drill(0.into(), 0.into(), 1.into()),
    ];
    uncertain(&drill_spacing(&drills, &[], &Scalar::one()));
}

/// Both hardware consumers must report an undecided size cutoff.
#[test]
fn hardware_selection_retains_unknown_diameter_in_spacing_and_distribution() {
    let board = board(vec![drill(
        0.into(),
        0.into(),
        Scalar::one() + unknown_zero(),
    )]);
    uncertain(&mounting_hole_spacing_readiness(&board, &scalar("0.5")));
    uncertain(&super::mechanical::mounting_hole_distribution_readiness(
        &board,
        &Scalar::from(4),
    ));
}

/// Check the coverage status, blocking count and source of a failed gap order.
#[test]
fn unresolved_drill_spacing_becomes_a_blocking_readiness_receipt() {
    let mut findings = Vec::new();
    let coverage = crate::ReadinessRunner::new([crate::Check::DrillSpacing])
        .run(&mut findings, |_, sink| {
            sink.extend(drill_spacing(
                &pair(),
                &[],
                &(Scalar::one() + unknown_zero()),
            ));
            Ok::<_, std::convert::Infallible>(crate::CheckRunDisposition::Executed)
        })
        .unwrap();
    assert_eq!(
        coverage.checks[0].status,
        crate::CheckExecutionStatus::Uncertain
    );
    assert_eq!(coverage.blocking_count(), 1);
    assert_eq!(findings[0].layers, ["drills"]);
}

/// Place a unit square on the front layer, with a gold-finger net for
/// exercising both disk intersection and contact-based review.
fn finger(x: f64) -> crate::kicad::CopperFeature {
    crate::kicad::CopperFeature {
        net: Some("GOLD".into()),
        layer: "F.Cu".into(),
        kind: crate::kicad::CopperKind::Pad,
        location: [crate::geometry::exact_real(x), 0.into()],
        region: polygons_to_profile(vec![rect_polygon([x, 0.], [1., 1.], 0.)], None),
    }
}

/// A keepout enclosing the whole unit pad must yield one square even
/// when its radius or its right extremum has no finite upper bound in f64.
fn enclosed_pad(x: Scalar, clearance: Scalar) {
    let mut model = board(vec![drill(x, 0.into(), 2.into())]);
    model.copper.push(finger(0.));
    let findings = super::drill::drill_to_copper_clearance(&model, &[], &clearance, &[], &0.into());
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(
        findings[0].check, "drill-to-copper-clearance",
        "{findings:?}"
    );
    assert_eq!(findings[0].total_area, 1.);
    assert_eq!(findings[0].layers, ["F.Cu"]);
}

/// Overflow in a scheduling hint cannot abort exact intersection.
#[test]
fn native_keepout_supports_superrange_radius() {
    enclosed_pad(0.into(), scalar("1e400"));
}

/// Both inputs project finitely. Their sum overflows binary64.
#[test]
fn native_keepout_retains_overflowing_query_box() {
    enclosed_pad(scalar("1e308"), scalar("1.1e308"));
}

/// A disjoint drill, an excluded layer and an exempt plated pair need
/// no finite report center. Neither clearance check may demand one.
#[test]
fn native_keepout_projects_only_required_markers() {
    let mut model = board(vec![drill(scalar("1e400"), 0.into(), 1.into())]);
    model.copper.push(finger(0.));
    for layers in [vec![], vec!["B.Cu".to_owned()]] {
        assert!(
            super::drill::drill_to_copper_clearance(&model, &[], &1.into(), &layers, &0.into())
                .is_empty()
        );
        assert!(
            super::board::gold_finger_drill_keepout_readiness(
                &model,
                &[],
                &layers,
                &1.into(),
                &0.into()
            )
            .is_empty()
        );
    }
    model.drills[0].net = Some("GOLD".into());
    assert!(
        super::drill::drill_to_copper_clearance(&model, &[], &scalar("2e400"), &[], &0.into())
            .is_empty()
    );
}

/// A failed pad between two valid intersections cannot erase either.
#[test]
fn native_keepout_retains_independent_intersections() {
    let mut model = board(vec![drill(0.into(), 0.into(), 6.into())]);
    let mut bad = finger(0.);
    bad.region = polygons_to_profile(
        vec![crate::geometry::polygon_from_points(vec![])],
        Some(crate::LayerMetadata {
            name: "bad pad".into(),
        }),
    );
    model.copper = vec![finger(-1.), bad, finger(1.)];
    let findings = super::drill::drill_to_copper_clearance(&model, &[], &0.into(), &[], &0.into());
    assert_eq!(
        findings
            .iter()
            .map(|v| v.check.as_str())
            .collect::<Vec<_>>(),
        [
            "drill-to-copper-clearance",
            "geometry-uncertainty",
            "drill-to-copper-clearance"
        ]
    );
    assert!(findings[1].message.as_deref().unwrap().contains("bad pad"));
    assert_eq!(findings[0].total_area, 1.);
    assert_eq!(findings[2].total_area, 1.);
}

/// A negative diameter cannot be rescued by a positive clearance.
#[test]
fn native_keepout_rejects_negative_diameter() {
    let mut model = board(vec![drill(5.into(), 5.into(), (-1).into())]);
    model.copper.push(finger(0.));
    uncertain(&super::drill::drill_to_copper_clearance(
        &model,
        &[],
        &1.into(),
        &[],
        &0.into(),
    ));
    uncertain(&super::drill::board_outline_drill_clearance(
        "test",
        "board",
        model.board_outline.as_ref().unwrap(),
        &model.drills,
        &[],
        &1.into(),
        &0.into(),
    ));
    uncertain(&super::board::gold_finger_drill_keepout_readiness(
        &model,
        &[],
        &[],
        &1.into(),
        &0.into(),
    ));
}

/// A radius beyond f64 still reaches the selected finger at X = 2.
#[test]
fn native_keepout_gold_extreme_radius() {
    let mut model = board(vec![drill(0.into(), 0.into(), 1.into())]);
    model.copper.push(finger(2.));
    let findings = super::board::gold_finger_drill_keepout_readiness(
        &model,
        &[],
        &[],
        &scalar("1e400"),
        &0.into(),
    );
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "gold-finger-drill-keepout-readiness");
    assert_eq!(findings[0].locations, [[0., 0.], [2., 0.]]);
}

/// The finger begins at 1.5. Decided equality counts as contact,
/// while an unresolved comparison must never also report a hit.
#[test]
fn native_keepout_gold_requires_decided_contact() {
    let mut model = board(vec![drill(0.into(), 0.into(), 1.into())]);
    model.copper.push(finger(2.));
    let review = |gap: Scalar| {
        super::board::gold_finger_drill_keepout_readiness(&model, &[], &[], &gap, &0.into())
    };
    assert!(review(scalar("0.99999999999999999")).is_empty());
    assert_eq!(
        review(1.into())[0].check,
        "gold-finger-drill-keepout-readiness"
    );
    uncertain(&review(Scalar::one() + unknown_zero()));
}

/// A diameter just at the unresolved lower limit cannot establish
/// whether a plated hole crossing the board should be reviewed.
#[test]
fn native_drill_rule_requires_castellation_order() {
    let model = board(vec![drill(0.into(), 1.into(), 1.into())]);
    uncertain(&super::drill::castellation_hole_readiness(
        &model,
        &(Scalar::one() + unknown_zero()),
        &0.into(),
    ));
}

/// Missing order at the route limit cannot excuse a mechanical hole.
#[test]
fn native_drill_rule_requires_slot_order() {
    let mut model = board(vec![drill(0.into(), 1.into(), 1.into())]);
    model.drills[0].plated = false;
    uncertain(&super::drill::routed_slot_readiness(
        &model,
        &(Scalar::one() + unknown_zero()),
    ));
}

/// An undecided upper bound is neither a certified excess nor a pass.
#[test]
fn native_drill_rule_requires_aspect_order() {
    let holes = [drill(0.into(), 0.into(), 1.into())];
    let findings = super::drill::drill_aspect_ratio(
        "drills",
        &holes,
        &1.into(),
        &(Scalar::one() + unknown_zero()),
    );
    uncertain(&findings);
    assert_eq!(findings[0].layers, ["drills"]);
}

/// Both nearest-anchor checks need a unique ordered choice or a
/// certified tie. The second pad's anchor is at an unresolved distance.
#[test]
fn native_drill_rule_requires_nearest_order() {
    let mut model = board(vec![drill(0.into(), 0.into(), 1.into())]);
    model.copper = vec![finger(-1.), finger(1.)];
    model.copper[1].location[0] += unknown_zero();
    uncertain(&super::drill::annular_ring(&model, &1.into(), &[]));
    uncertain(&super::drill::annular_ring_tolerance(
        &model,
        &1.into(),
        &1.into(),
        &[],
    ));
}

/// With diameter four and zero clearance, only separations below four
/// violate. The extra drills at -3 and 1 touch exactly. Spatial order
/// differs from the required board-then-extra pair order.
#[test]
fn drill_spacing_orders_each_overlapping_pair_once_across_both_inputs() {
    let holes = [0, 3, -3, 1, -2].map(|x| drill(x.into(), 0.into(), 4.into()));
    let (board, extra) = holes.split_at(2);
    let findings = drill_spacing(board, extra, &Scalar::zero());
    let pairs = [(0, 3), (0, -3), (0, 1), (0, -2), (3, 1), (-3, -2), (1, -2)];
    assert_eq!(findings.len(), pairs.len());
    for (finding, (left, right)) in findings.iter().zip(pairs) {
        assert_eq!(finding.check, "drill-spacing");
        assert_eq!(
            finding.locations,
            [[f64::from(left), 0.0], [f64::from(right), 0.0]]
        );
    }
}

/// Two coincident unit drills at each of three separated locations.
/// The middle pair cannot supply a finite marker, but each ordinary
/// pair still has signed gap -1.
#[test]
fn independent_drill_spacing_keeps_both_neighbors() {
    let holes = [0.into(), scalar("1e400"), 10.into()].map(|x| drill(x, 0.into(), 1.into()));
    let findings = drill_spacing(&holes, &holes, &0.into());
    assert_eq!(
        findings
            .iter()
            .map(|v| v.check.as_str())
            .collect::<Vec<_>>(),
        ["drill-spacing", "geometry-uncertainty", "drill-spacing"]
    );
    assert_eq!(findings[0].locations, [[0., 0.]; 2]);
    assert_eq!(findings[2].locations, [[10., 0.]; 2]);
}

/// Preserve source order in both comparison passes, including the
/// unresolved diameter at the shared middle record.
#[test]
fn independent_drill_table_conflicts_survive_missing_order() {
    let holes = [0, 10, 20].map(|x| drill(x.into(), 0.into(), 1.into()));
    let points = [0, 10, 20].map(|x| point(x.into(), Some(1.into())));
    let mut extra = [0, 10, 20].map(|x| drill(x.into(), 0.into(), 2.into()));
    extra[1].diameter += unknown_zero();
    let findings = drill_table_consistency(&holes, &extra, &points, &1.into());
    assert_eq!(findings.len(), 2);
    for v in findings {
        assert_eq!(v.check, "geometry-uncertainty")
    }
    extra[0].diameter = 3.into();
    extra[2].diameter = 3.into();
    let findings = drill_table_consistency(&holes, &extra, &points, &1.into());
    assert_eq!(findings.len(), 6);
    for row in findings.as_chunks::<3>().0 {
        assert_eq!(row[0].check, "drill-table-consistency");
        assert_eq!(row[0].locations, [[0., 0.]; 2]);
        uncertain(&row[1..2]);
        assert_eq!(row[2].check, "drill-table-consistency");
        assert_eq!(row[2].locations, [[20., 0.]; 2]);
    }
    assert_eq!(findings[1].layers, ["KiCad drills", "Excellon drills"]);
    assert_eq!(findings[4].layers, ["Excellon drills", "IPC-D-356 drills"]);
}

/// All three plated holes lack a matching pad. The middle marker
/// cannot be displayed and must not replace either other finding.
#[test]
fn independent_drill_plating_keeps_visible_holes() {
    let model = board(
        [0.into(), scalar("1e400"), 10.into()]
            .map(|x| drill(x, 0.into(), 1.into()))
            .into(),
    );
    let findings = super::drill::plating_intent(&model, &[], &1.into());
    assert_eq!(
        findings
            .iter()
            .map(|v| v.check.as_str())
            .collect::<Vec<_>>(),
        ["plating-intent", "geometry-uncertainty", "plating-intent"]
    );
    assert_eq!(findings[0].locations, [[0., 0.]]);
    assert_eq!(findings[2].locations, [[10., 0.]]);
}

/// An outside pair of plated disks survives a failed diameter query
/// in each outline rule. The center X coordinates show source order.
#[test]
fn independent_drill_outline_findings_survive_an_invalid_disk() {
    let model = board(vec![
        drill((-1).into(), 5.into(), 1.into()),
        drill(5.into(), 5.into(), (-1).into()),
        drill(21.into(), 5.into(), 1.into()),
    ]);
    for findings in [
        super::drill::board_outline_drill_clearance(
            "drills",
            "board",
            model.board_outline.as_ref().unwrap(),
            &model.drills,
            &[],
            &0.into(),
            &0.into(),
        ),
        super::drill::castellation_hole_readiness(&model, &2.into(), &0.into()),
        super::drill::castellation_intent(&model, &0.into()),
    ] {
        assert_eq!(findings.len(), 3);
        assert_eq!(findings[0].locations, [[-1., 5.]]);
        uncertain(&findings[1..2]);
        assert_eq!(findings[2].locations, [[21., 5.]]);
    }
}

/// Strict contact with a finger counts. Tangency has no regularized
/// area for clearance. The whole square has area exactly one.
#[test]
fn native_keepout_distinguishes_area_and_contact() {
    let mut model = board(vec![drill(0.into(), 0.into(), 1.into())]);
    model.copper.push(finger(2.));
    let review = |clearance: Scalar, area: Scalar| {
        super::drill::drill_to_copper_clearance(&model, &[], &clearance, &[], &area)
    };
    assert!(review(1.into(), 0.into()).is_empty());
    assert!(review(3.into(), 1.into()).is_empty());
    let expected = review(3.into(), scalar("0.99999999999999999"));
    assert_eq!(expected.len(), 1);
    assert_eq!(expected[0].total_area, 1.);
    let result = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            uncertain(&review(3.into(), 0.into()));
            uncertain(&super::board::gold_finger_drill_keepout_readiness(
                &model,
                &[],
                &[],
                &1.into(),
                &0.into(),
            ));
        },
    );
    assert!(result.result.is_err());
    assert_eq!(
        serde_json::to_value(expected).unwrap(),
        serde_json::to_value(review(3.into(), 0.into())).unwrap()
    );
}

/// The first of two tied anchors has disk radius 2 and nominal
/// ring 1. Registration by 0.5 leaves exactly 0.5. Unresolved orders at
/// either threshold must survive under a preview caller as well.
#[test]
fn native_drill_rule_preserves_ring_ties_and_limits() {
    let mut model = board(vec![drill(0.into(), 0.into(), 2.into())]);
    model.copper = vec![finger(-1.), finger(1.)];
    model.copper[0].region = polygons_to_profile(
        vec![crate::geometry::circle_polygon([-1., 0.], 2., 16)],
        None,
    );
    for policy in [
        crate::PREDICATE_POLICY,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    ] {
        let _ = hypercurve::evaluate_under(policy, || {
            assert!(super::drill::annular_ring(&model, &1.into(), &[]).is_empty());
            assert!(
                super::drill::annular_ring_tolerance(&model, &scalar("0.5"), &scalar("0.5"), &[])
                    .is_empty()
            );
            uncertain(&super::drill::annular_ring(
                &model,
                &(Scalar::one() + unknown_zero()),
                &[],
            ));
            uncertain(&super::drill::annular_ring_tolerance(
                &model,
                &scalar("0.5"),
                &(scalar("0.5") + unknown_zero()),
                &[],
            ));
        });
    }
}

/// An excluded plated record cannot mask a denied comparison on the
/// following non-plated hole. The original board is reusable after denial.
#[test]
fn native_drill_rule_skips_only_inapplicable_slots_during_denial() {
    let mut model = board(pair());
    model.drills[1].plated = false;
    let review = || super::drill::routed_slot_readiness(&model, &2.into());
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            uncertain(&review());
        },
    );
    assert!(denied.result.is_err());
    let findings = review();
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "routed-slot-readiness");
    assert_eq!(findings[0].locations, [[2., 0.]]);
}

/// A coarse bucket can contain the separated box as well as the two
/// contacting boxes. Only a proved separation can drop a candidate.
/// Missing point bounds and an unrepresentable radius retain every pad.
#[test]
fn native_keepout_grid_rejects_certified_axis_gaps() {
    let pads = [finger(0.), finger(4.), finger(8.)];
    let index =
        super::spatial::NativeRegionSpatialIndex::new(pads.iter().map(|f| &f.region), &16.into())
            .unwrap();
    let at = |x: Scalar, r: Scalar| index.candidates_near_point(&[x, 0.into()], &r).unwrap();
    assert_eq!(at(2.into(), scalar("1.5")), [0, 1]);
    assert_eq!(at(2.into(), 1.into()), Vec::<usize>::new());
    assert_eq!(at(2.into(), scalar("1e400")), [0, 1, 2]);
    assert_eq!(at(scalar("1e400"), 1.into()), [0, 1, 2]);
}

mod keepout;
mod spread;
