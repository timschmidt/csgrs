//! Shared native point and drill fixtures for policy, range and proximity checks.

use super::*;
use crate::geometry::{polygons_to_profile, rect_polygon};
use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use crate::scalar::scalar;

/// Select one point consumer and its board fixture.
#[derive(Clone, Copy, Debug)]
enum Rule {
    /// Check grounding near the board boundary.
    Edge,
    /// Look for a ground near a shield connection.
    Chassis,
    /// Look for a ground near a high-speed via.
    Return,
    /// Require a distinct power via.
    Power,
    /// Look for the other member of a differential pair.
    PairProximity,
    /// Look for a ground near a paired transition.
    PairReturn,
    /// Review nonplated drill pitch.
    Mouse,
}

/// Keep the exercise order aligned with the readiness receipt checks.
const RULES: [Rule; 7] = [
    Rule::Edge,
    Rule::Chassis,
    Rule::Return,
    Rule::Power,
    Rule::PairProximity,
    Rule::PairReturn,
    Rule::Mouse,
];

/// Hold via copper near an edge while varying its native anchor independently.
fn copper(net: &str, x: Scalar) -> CopperFeature {
    CopperFeature {
        layer: "F.Cu".into(),
        net: Some(net.into()),
        kind: CopperKind::Via,
        // Public anchors are independent of the carrier. Keep the edge-band
        // fixture finite while exercising native anchors at their own boundary.
        region: polygons_to_profile(vec![rect_polygon([0.95, 0.0], [0.1, 0.1], 0.0)], None),
        location: [x, Scalar::zero()],
    }
}

/// Place a nonplated drill of diameter 0.4 on the X axis.
fn drill(x: Scalar) -> DrillFeature {
    DrillFeature {
        location: [x, Scalar::zero()],
        diameter: scalar("0.4"),
        plated: false,
        net: None,
    }
}

impl Rule {
    /// Build rule-specific nets or drill pairs inside a common square outline model.
    fn board(self, center: Scalar, neighbor: Scalar) -> BoardModel {
        let drills = if matches!(self, Self::Mouse) {
            vec![drill(center.clone()), drill(neighbor.clone())]
        } else {
            vec![]
        };
        let copper = match self {
            Self::Chassis => vec![copper("SHIELD", center), copper("GND", neighbor)],
            Self::Power => vec![copper("VCC", center), copper("VCC", neighbor)],
            Self::PairProximity => vec![copper("USB_DP", center), copper("USB_DM", neighbor)],
            Self::PairReturn => vec![
                copper("USB_DP", center.clone()),
                copper("USB_DM", center),
                copper("GND", neighbor),
            ],
            Self::Mouse => vec![],
            _ => vec![
                copper("USB_DP", center.clone()),
                copper("GND", neighbor.clone()),
            ],
        };
        BoardModel {
            source: "native point consumer fixture".into(),
            copper,
            drills,
            board_outline: Some(polygons_to_profile(
                vec![rect_polygon([0.0, 0.0], [2.0, 2.0], 0.0)],
                None,
            )),
            panel_features: None,
        }
    }

    /// Review all layers at the supplied search radius.
    fn run(self, board: &BoardModel, radius: &Scalar) -> Vec<Violation> {
        self.run_selected(board, radius, &[])
    }

    /// Dispatch with the supplied layer filter where supported and fixed ancillary limits.
    fn run_selected(
        self,
        board: &BoardModel,
        radius: &Scalar,
        layers: &[String],
    ) -> Vec<Violation> {
        match self {
            Self::Edge => {
                edge_stitching_readiness(board, layers, &scalar("0.2"), radius, &Scalar::zero())
            }
            Self::Chassis => chassis_stitching_readiness(board, layers, radius),
            Self::Return => return_path_readiness(board, radius, layers),
            Self::Power => power_via_array_readiness(board, layers, radius),
            Self::PairProximity => differential_pair_via_proximity_readiness(board, layers, radius),
            Self::PairReturn => differential_pair_via_return_readiness(board, layers, radius),
            Self::Mouse => mouse_bite_readiness(
                board,
                &[],
                &scalar("0.2"),
                &scalar("0.5"),
                &Scalar::zero(),
                radius,
            ),
        }
    }
}

/// Force refusal at a mathematical zero to exercise threshold ties.
fn unknown_zero() -> Scalar {
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    crate::test_support::terminal_zero(&sine * &sine + &cosine * &cosine - Scalar::one())
}

/// Require a single blocking uncertainty for the board.
fn uncertain(findings: &[Violation]) {
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(findings[0].check, "geometry-uncertainty", "{findings:?}");
}

/// Exercise the native range and closed threshold for each point consumer.
macro_rules! consumer {
    ($name:ident, $rule:ident) => {
        /// Run the shared controls for this point consumer.
        mod $name {
            use super::*;
            /// Certify a unit separation beyond finite marker range.
            #[test]
            fn huge_native_centers_do_not_require_report_values() {
                let x = scalar("1e400");
                let board = Rule::$rule.board(x.clone(), x + Scalar::one());
                assert!(Rule::$rule.run(&board, &2.into()).is_empty());
            }
            /// Use a native radius larger than binary64 can represent.
            #[test]
            fn huge_native_radius_preserves_neighbors() {
                let board = Rule::$rule.board(0.into(), 1.into());
                assert!(Rule::$rule.run(&board, &scalar("1e400")).is_empty());
            }
            /// Do not infer isolation when a closed radius tie is undecidable.
            #[test]
            fn unresolved_radius_is_not_certified_absence() {
                let board = Rule::$rule.board(0.into(), 1.into());
                uncertain(&Rule::$rule.run(&board, &(Scalar::one() + unknown_zero())));
            }
        }
    };
}

consumer!(edge, Edge);
consumer!(chassis, Chassis);
consumer!(return_path, Return);
consumer!(power, Power);
consumer!(pair_proximity, PairProximity);
consumer!(pair_return, PairReturn);
consumer!(mouse, Mouse);

#[test]
/// Distinguish chassis anchors one unit apart at two to the fifty-third.
fn chassis_native_separation_survives_equal_float_projections() {
    let x = scalar("9007199254740992");
    let board = Rule::Chassis.board(x.clone(), x + Scalar::one());
    let findings = Rule::Chassis.run(&board, &scalar("0.5"));
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "chassis-stitching-readiness");
}

#[test]
/// Preserve the edge anchor gap despite identical rounded coordinates.
fn edge_native_separation_survives_equal_float_projections() {
    let x = scalar("9007199254740992");
    let board = Rule::Edge.board(x.clone(), x + Scalar::one());
    let findings = Rule::Edge.run(&board, &scalar("0.5"));
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "edge-stitching-readiness");
}

#[test]
/// Exclude a unit gap for a negative chassis search radius.
fn chassis_negative_radius_cannot_become_positive_by_squaring() {
    let board = Rule::Chassis.board(0.into(), 1.into());
    assert_eq!(Rule::Chassis.run(&board, &(-2).into()).len(), 1);
}

#[test]
/// Exclude a unit gap for a negative edge search radius.
fn edge_negative_radius_cannot_become_positive_by_squaring() {
    let board = Rule::Edge.board(0.into(), 1.into());
    assert_eq!(Rule::Edge.run(&board, &(-2).into()).len(), 1);
}

#[test]
/// Reject a chassis match at zero distance under a negative radius.
fn chassis_negative_radius_rejects_coincident_centers() {
    let board = Rule::Chassis.board(0.into(), 0.into());
    assert_eq!(Rule::Chassis.run(&board, &(-2).into()).len(), 1);
}

#[test]
/// Reject an edge match at zero distance under a negative radius.
fn edge_negative_radius_rejects_coincident_centers() {
    let board = Rule::Edge.board(0.into(), 0.into());
    assert_eq!(Rule::Edge.run(&board, &(-2).into()).len(), 1);
}

#[test]
/// A possible nonplated neighbor cannot be silently discarded.
fn mouse_unresolved_diameter_cannot_disappear_from_candidates() {
    let mut board = Rule::Mouse.board(0.into(), 1.into());
    board.drills[0].diameter = scalar("0.5") + unknown_zero();
    uncertain(&Rule::Mouse.run(&board, &2.into()));
}

#[test]
/// A certified neighbor suffices when no nearest ordering is needed.
fn mouse_irrelevant_nearest_order_does_not_block_valid_pitch() {
    let mut board = Rule::Mouse.board(0.into(), 1.into());
    board.drills.push(drill(Scalar::one() + unknown_zero()));
    assert!(Rule::Mouse.run(&board, &2.into()).is_empty());
}

#[test]
/// Test inclusive membership at one and isolation just below one.
fn finite_closed_radius_and_strict_outside_are_preserved() {
    for rule in RULES {
        let board = rule.board(0.into(), 1.into());
        assert!(rule.run(&board, &Scalar::one()).is_empty(), "{rule:?}");
        let outside = rule.run(&board, &scalar("0.9999999999999999"));
        assert!(!outside.is_empty(), "{rule:?}");
        assert!(
            outside
                .iter()
                .all(|finding| finding.check != "geometry-uncertainty"),
            "{rule:?}: {outside:?}"
        );
    }
}

#[test]
/// Keep a certified alternative after an unresolved ground candidate.
fn certified_ground_match_wins_after_an_unresolved_candidate() {
    for rule in [Rule::Edge, Rule::Chassis, Rule::Return, Rule::PairReturn] {
        let mut board = rule.board(0.into(), Scalar::one() + unknown_zero());
        board.copper.push(copper("GND", scalar("0.5")));
        assert!(rule.run(&board, &Scalar::one()).is_empty(), "{rule:?}");
    }
}

#[test]
/// Every warning that needs a superrange marker must fail explicitly.
fn required_unprojectable_finding_markers_fail_typed_for_every_consumer() {
    for rule in RULES {
        let x = scalar("1e400");
        let board = rule.board(x.clone(), x + Scalar::from(10));
        uncertain(&rule.run(&board, &Scalar::one()));
    }
}

#[test]
/// Warm each rule, deny solver work, then retry outside the scope.
fn exhausted_checks_reject_warm_results_and_retry_after_scope() {
    let boards = RULES.map(|rule| rule.board(0.into(), 1.into()));
    for (rule, board) in RULES.into_iter().zip(&boards) {
        assert!(rule.run(board, &2.into()).is_empty());
    }
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for (rule, board) in RULES.into_iter().zip(&boards) {
                uncertain(&rule.run(board, &2.into()));
            }
        },
    );
    assert!(denied.result.is_err());
    for (rule, board) in RULES.into_iter().zip(&boards) {
        assert!(rule.run(board, &2.into()).is_empty());
    }
}

#[test]
/// Reject a previously denied scope before an empty check returns.
fn exhausted_empty_fast_paths_retain_failure() {
    let mut board = Rule::Mouse.board(0.into(), 1.into());
    board.drills.clear();
    board.board_outline = None;
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for rule in RULES {
                uncertain(&rule.run(&board, &Scalar::one()));
            }
        },
    );
    assert!(denied.result.is_err());
}

#[test]
/// An enclosing preview preserves serialized strict radius failures.
fn enclosing_preview_cannot_decide_unresolved_native_radius() {
    for rule in RULES {
        let board = rule.board(0.into(), 1.into());
        let radius = Scalar::one() + unknown_zero();
        let direct = serde_json::to_vec(&rule.run(&board, &radius)).unwrap();
        let preview =
            hypercurve::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, || {
                let findings = rule.run(&board, &radius);
                uncertain(&findings);
                serde_json::to_vec(&findings).unwrap()
            })
            .certified()
            .unwrap();
        assert_eq!(direct, preview, "{rule:?}");
    }
}

#[test]
/// Attribute each refusal to its original board and block coverage.
fn every_consumer_retains_a_blocking_uncertainty_receipt() {
    use crate::Check;
    let checks = [
        Check::EdgeStitchingReadiness,
        Check::ChassisStitchingReadiness,
        Check::ReturnPathReadiness,
        Check::PowerViaArrayReadiness,
        Check::DifferentialPairViaProximityReadiness,
        Check::DifferentialPairViaReturnReadiness,
        Check::MouseBiteReadiness,
    ];
    for (rule, check) in RULES.into_iter().zip(checks) {
        let board = rule.board(0.into(), 1.into());
        let mut findings = Vec::new();
        let coverage = crate::ReadinessRunner::new([check])
            .run(&mut findings, |_, sink| {
                sink.extend(rule.run(&board, &(Scalar::one() + unknown_zero())));
                Ok::<_, std::convert::Infallible>(crate::CheckRunDisposition::Executed)
            })
            .unwrap();
        assert_eq!(
            coverage.checks[0].status,
            crate::CheckExecutionStatus::Uncertain,
            "{rule:?}"
        );
        assert_eq!(coverage.blocking_count(), 1);
        assert_eq!(findings[0].layers, [board.source]);
    }
}

#[test]
/// Excluded layers require neither distance nor finite markers.
fn selected_out_centers_do_not_require_projection_or_matching() {
    for rule in RULES
        .into_iter()
        .filter(|rule| !matches!(rule, Rule::Mouse))
    {
        let board = rule.board(scalar("1e400"), scalar("-1e400"));
        assert!(
            rule.run_selected(&board, &(Scalar::one() + unknown_zero()), &["B.Cu".into()])
                .is_empty(),
            "{rule:?}"
        );
    }
}

#[test]
/// Plated holes bypass diameter and pitch review.
fn mouse_plated_drill_does_not_require_eligibility_facts() {
    let mut board = Rule::Mouse.board(scalar("1e400"), scalar("-1e400"));
    for drill in &mut board.drills {
        drill.plated = true;
        drill.diameter = scalar("0.5") + unknown_zero();
    }
    assert!(Rule::Mouse.run(&board, &scalar("1e400")).is_empty());
}

/// Check board drills against decimal pitch bounds and the 0.2 to 0.5 diameter rules.
fn mouse_with_pitch(board: &BoardModel, minimum: &str, maximum: &str) -> Vec<Violation> {
    mouse_bite_readiness(
        board,
        &[],
        &scalar("0.2"),
        &scalar("0.5"),
        &scalar(minimum),
        &scalar(maximum),
    )
}

#[test]
/// Four drills have certified shortfalls despite a refused alternative.
fn mouse_certified_bad_pair_wins_over_an_unresolved_candidate() {
    let zero = unknown_zero();
    let mut board = Rule::Mouse.board(0.into(), scalar("0.4") + &zero);
    board
        .drills
        .extend([drill(scalar("0.1")), drill(scalar("0.5") + zero)]);
    let findings = mouse_with_pitch(&board, "0.4", "2");
    assert_eq!(findings.len(), 4, "{findings:?}");
    assert!(
        findings
            .iter()
            .all(|finding| finding.check == "mouse-bite-readiness")
    );
}

#[test]
/// A known neighbor cannot excuse an undecided shortfall.
fn mouse_valid_neighbor_cannot_erase_unresolved_minimum_pitch() {
    let mut board = Rule::Mouse.board(0.into(), scalar("0.4") + unknown_zero());
    board.drills.push(drill(1.into()));
    uncertain(&mouse_with_pitch(&board, "0.4", "2"));
}

#[test]
/// An alternate neighbor suffices when a possible pair is safely spaced.
fn mouse_unresolved_maximum_membership_can_be_irrelevant() {
    let mut board = Rule::Mouse.board(0.into(), Scalar::one() + unknown_zero());
    board.drills.push(drill(scalar("0.5")));
    assert!(mouse_with_pitch(&board, "0.4", "1").is_empty());
}

#[test]
/// Retain three proved shortfalls even when nearest order fails.
fn mouse_unresolved_bad_neighbor_order_retains_a_certified_finding() {
    let mut board = Rule::Mouse.board(0.into(), 1.into());
    board.drills.push(drill(Scalar::one() + unknown_zero()));
    let findings = mouse_with_pitch(&board, "1.5", "2");
    assert_eq!(findings.len(), 3, "{findings:?}");
    assert!(
        findings
            .iter()
            .all(|finding| finding.check == "mouse-bite-readiness")
    );
}

#[test]
/// Coincident copies on two layers provide no distinct power neighbor.
fn power_coincident_layer_copies_are_not_distinct_neighbors() {
    let mut board = Rule::Power.board(0.into(), 0.into());
    board.copper[1].layer = "B.Cu".into();
    let findings = Rule::Power.run(&board, &Scalar::one());
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].layers, ["B.Cu", "F.Cu"]);
    assert_eq!(findings[0].locations, [[0.0, 0.0]; 2]);
}

#[test]
/// Unresolved distinctness cannot prove isolation.
fn power_unresolved_distinctness_cannot_become_isolation() {
    let board = Rule::Power.board(0.into(), unknown_zero());
    uncertain(&Rule::Power.run(&board, &Scalar::one()));
}

#[test]
/// A distinct power via settles the search despite a refused earlier candidate.
fn power_certified_distinct_neighbor_wins_after_unresolved_distinctness() {
    let mut board = Rule::Power.board(0.into(), unknown_zero());
    board.copper.push(copper("VCC", scalar("0.5")));
    assert!(Rule::Power.run(&board, &Scalar::one()).is_empty());
}

#[test]
/// Nearby copies of both differential nets supply alternative witnesses.
fn differential_certified_alternatives_resolve_both_sides() {
    let mut board = Rule::PairProximity.board(0.into(), Scalar::one() + unknown_zero());
    board.copper.extend([
        copper("USB_DP", scalar("0.5")),
        copper("USB_DM", scalar("0.5")),
    ]);
    assert!(Rule::PairProximity.run(&board, &Scalar::one()).is_empty());
}

#[test]
/// Verify the closest violating neighbor in each direction.
fn mouse_finite_nearest_bad_marker_is_preserved() {
    let mut board = Rule::Mouse.board(0.into(), scalar("0.3"));
    board.drills.push(drill(scalar("0.1")));
    let findings = mouse_with_pitch(&board, "0.4", "1.2");
    assert_eq!(findings.len(), 3);
    assert_eq!(findings[0].locations, [[0.0, 0.0], [0.1, 0.0]]);
    assert_eq!(findings[1].locations, [[0.3, 0.0], [0.1, 0.0]]);
    assert_eq!(findings[2].locations, [[0.1, 0.0], [0.0, 0.0]]);
}

/// A possible neighbor blocks an isolation claim only within reach.
/// Distant sidecar holes retain their independent warnings.
#[test]
fn mouse_independent_isolation_with_unknown_diameter() {
    let mut board = Rule::Mouse.board(0.into(), 1.into());
    board.drills[0].diameter = scalar("0.5") + unknown_zero();
    let findings = mouse_bite_readiness(
        &board,
        &[drill(10.into())],
        &scalar("0.2"),
        &scalar("0.5"),
        &scalar("0.4"),
        &Scalar::one(),
    );
    assert_eq!(findings.len(), 2, "{findings:?}");
    uncertain(&findings[..1]);
    assert_eq!(findings[1].locations, [[10.0, 0.0]]);
}

/// An unresolved minimum does not affect diameter evidence or
/// a separate pair strictly below that minimum.
#[test]
fn mouse_independent_pairs_and_diameter_after_unknown_pitch() {
    let mut board = Rule::Mouse.board(0.into(), scalar("0.4") + unknown_zero());
    board.drills[0].diameter = scalar("0.1");
    board
        .drills
        .extend([drill(10.into()), drill(scalar("10.25"))]);
    let findings = mouse_with_pitch(&board, "0.4", "1");
    assert_eq!(findings.len(), 4, "{findings:?}");
    assert_eq!(findings[0].locations, [[0.0, 0.0]]);
    uncertain(&findings[1..2]);
    assert_eq!(findings[2].locations, [[10.0, 0.0], [10.25, 0.0]]);
    assert_eq!(findings[3].locations, [[10.25, 0.0], [10.0, 0.0]]);
}

/// Failure to mark an isolated drill cannot erase either finite neighbor.
#[test]
fn mouse_independent_isolation_survives_marker_failure() {
    let mut board = Rule::Mouse.board(0.into(), scalar("1e400"));
    board.drills.push(drill(10.into()));
    let findings = mouse_with_pitch(&board, "0.4", "1");
    assert_eq!(findings.len(), 3, "{findings:?}");
    assert_eq!(findings[0].locations, [[0.0, 0.0]]);
    uncertain(&findings[1..2]);
    assert_eq!(findings[2].locations, [[10.0, 0.0]]);
}

/// Unresolved eligibility near a valid drill proves neither a shortfall
/// nor isolation, even when the center gap itself is too small.
#[test]
fn mouse_independent_candidate_must_qualify_before_a_shortfall() {
    let mut board = Rule::Mouse.board(0.into(), scalar("0.1"));
    board.drills[0].diameter = scalar("0.5") + unknown_zero();
    uncertain(&mouse_with_pitch(&board, "0.4", "1"));
}

/// A small eligible pair is still reportable next to an ambiguous
/// third drill. Its location cannot be chosen as the nearest marker.
#[test]
fn mouse_independent_closer_unknown_cannot_replace_proved_pair() {
    let mut board = Rule::Mouse.board(0.into(), scalar("0.25"));
    let mut possible = drill(scalar("0.125"));
    possible.diameter = scalar("0.5") + unknown_zero();
    board.drills.push(possible);
    let findings = mouse_with_pitch(&board, "0.4", "1");
    assert_eq!(findings.len(), 3, "{findings:?}");
    uncertain(&findings[..1]);
    assert_eq!(findings[1].locations, [[0.0, 0.0], [0.25, 0.0]]);
    assert_eq!(findings[2].locations, [[0.25, 0.0], [0.0, 0.0]]);
}

/// The scaled basis enclosure remains wider than a binary64 zero cell
/// at the projection floor. A marker cannot assume the exact identity.
fn unresolved_marker() -> Scalar {
    let value = unknown_zero() * scalar("1e1300");
    let [lo, hi] = value.certified_rational_interval(-4096).unwrap();
    assert!(lo.to_f64_lossy() != Some(0.0) || hi.to_f64_lossy() != Some(0.0));
    value
}

/// A blocked report coordinate cannot supply a marker at the origin.
/// A netted feature needs no marker, so the same coordinate is immaterial.
#[test]
fn report_anchor_requires_proved_rounding_only_for_a_finding() {
    let mut board = Rule::Power.board(unresolved_marker(), Scalar::one());
    assert!(super::board::copper_net_intent(&board, &[]).is_empty());
    board.copper[0].net = None;
    let findings = super::board::copper_net_intent(&board, &[]);
    uncertain(&findings);
    assert!(findings[0].locations.is_empty());
    assert!(
        findings[0]
            .message
            .as_deref()
            .unwrap()
            .contains("copper-feature-location for F.Cu")
    );
}

/// The aspect rule depends only on thickness and diameter. An unresolved
/// center must block an excessive ratio's marker while a clean ratio passes.
#[test]
fn report_anchor_blocks_undecided_drill_marker() {
    let mut hole = drill(Scalar::one());
    hole.location[1] = unresolved_marker();
    let run = |limit| {
        super::drill::drill_aspect_ratio(
            "holes",
            std::slice::from_ref(&hole),
            &Scalar::from(2),
            &Scalar::from(limit),
        )
    };
    assert!(run(5).is_empty());
    let findings = run(4);
    uncertain(&findings);
    assert!(findings[0].locations.is_empty());
    assert!(
        findings[0]
            .message
            .as_deref()
            .unwrap()
            .contains("drill-location")
    );
}

/// A symbolic residual just above the midpoint between 1 and its successor
/// must round up consistently for point, copper and drill reports.
#[test]
fn report_anchor_rounds_the_retained_expression_once() {
    let x = unknown_zero() + scalar("1.000000000000000111022302462515654042363166809082031251");
    let feature = copper("pad", x.clone());
    let hole = drill(x);
    let expected = [1.0_f64.next_up(), 0.0];
    assert_eq!(
        crate::projection::report_point(&hole.location),
        Ok(expected)
    );
    assert_eq!(feature.try_location_f64(), Ok(expected));
    assert_eq!(hole.try_location_f64(), Ok(expected));
}

/// Refuse an interrupted expression even after
/// an earlier successful report. Clearing the flag permits retry.
#[test]
fn report_anchor_cancellation_is_retryable() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let stop = Arc::new(AtomicBool::new(false));
    let mut x = Scalar::pi();
    x.abort(stop.clone());
    let hole = drill(x);
    let expected = [std::f64::consts::PI, 0.0];
    assert_eq!(hole.try_location_f64(), Ok(expected));
    stop.store(true, Ordering::Relaxed);
    assert!(hole.try_location_f64().is_err());
    assert!(crate::projection::report_point(&hole.location).is_err());
    stop.store(false, Ordering::Relaxed);
    assert_eq!(hole.try_location_f64(), Ok(expected));
}

/// The coordinate failure carries its original scalar cause and layer.
/// Check X before Y, and never project a feature whose source already failed.
#[test]
fn report_anchor_keeps_first_failure_and_layer() {
    use crate::PcbGeometryCause::ReportCoordinate;
    use hyperreal::Problem;
    use std::error::Error as _;

    let mut feature = copper("trace", scalar("1e400"));
    feature.location[1] = unresolved_marker();
    let error = feature.try_location_f64().unwrap_err();
    assert_eq!(error.operation, "copper-feature-location");
    assert_eq!(error.source.as_deref(), Some("F.Cu"));
    assert_eq!(
        error.cause,
        Some(ReportCoordinate {
            axis: 0,
            problem: Problem::OutOfRange
        })
    );
    assert_eq!(
        error.source().unwrap().downcast_ref::<Problem>(),
        Some(&Problem::OutOfRange)
    );
    feature.location[0] = Scalar::zero();
    let error = feature.try_location_f64().unwrap_err();
    assert_eq!(
        error.cause,
        Some(ReportCoordinate {
            axis: 1,
            problem: Problem::UnknownZero
        })
    );
    assert!(error.detail.contains("Y report coordinate"));

    feature.region = feature.region.with_exact_construction_error("bad copper");
    let error = feature.try_location_f64().unwrap_err();
    assert!(error.detail.contains("bad copper"));
    assert!(error.cause.is_none());
}

/// A warm coordinate cannot authorize a marker under a denied shared
/// budget. Both the kept feature and the unlabelled point allow retry.
#[test]
fn report_anchor_respects_shared_denial_after_warming() {
    let feature = copper("pad", Scalar::pi());
    let expected = [std::f64::consts::PI, 0.0];
    assert_eq!(feature.try_location_f64(), Ok(expected));
    let result = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for error in [
                feature.try_location_f64().unwrap_err(),
                crate::projection::report_point(&feature.location).unwrap_err(),
            ] {
                assert!(error.detail.contains("budget exhausted"));
            }
        },
    );
    assert!(result.result.is_err());
    assert_eq!(feature.try_location_f64(), Ok(expected));
    assert_eq!(
        crate::projection::report_point(&feature.location),
        Ok(expected)
    );
}

/// A sufficient absolute enclosure can certify a zero display coordinate
/// while a strict geometry predicate still cannot decide equality.
#[test]
fn report_anchor_accepts_proved_display_zero() {
    let unresolved = unknown_zero();
    let hole = drill(unresolved.clone());
    let pad = copper("pad", unresolved);
    for marker in [
        hole.try_location_f64(),
        pad.try_location_f64(),
        crate::projection::report_point(&hole.location),
    ] {
        assert_eq!(marker.unwrap().map(f64::to_bits), [0, 0]);
    }
    assert!(crate::scalar::try_compare(&hole.location[0], &Scalar::zero()).is_err());
    let mut board = Rule::Power.board(unknown_zero(), Scalar::one());
    board.copper[0].net = None;
    let findings = super::board::copper_net_intent(&board, &[]);
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "copper-net-intent");
    assert_eq!(findings[0].locations, [[0., 0.]]);
    let mut hole = drill(Scalar::one());
    hole.location[1] = unknown_zero();
    let findings = super::drill::drill_aspect_ratio("holes", &[hole], &2.into(), &4.into());
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, "drill-aspect-ratio");
    assert_eq!(findings[0].locations, [[1., 0.]]);
    let tiny = drill(scalar("-1e-400"));
    assert_eq!(tiny.try_location_f64().unwrap().map(f64::to_bits), [0, 0]);
}
