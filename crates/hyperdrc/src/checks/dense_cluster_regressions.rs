//! Shared native pad fixtures and regression tests for dense clusters and assembly.

use super::*;
use crate::geometry::{polygons_to_profile, rect_polygon};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::scalar::scalar;

/// Select a cluster consumer and its independent failure fixture.
#[derive(Clone, Copy, Debug)]
enum Rule {
    /// Require two nearby registration targets on the pad layer.
    Fiducial,
    /// Require a nearby escape via.
    Escape,
    /// Measure the boundary gap from eligible vias to pads.
    ViaSpacing,
    /// Check pad boundaries for a narrow solder-mask web.
    MaskBridge,
}
/// Keep the iteration order aligned with the receipt test’s check array.
const RULES: [Rule; 4] = [
    Rule::Fiducial,
    Rule::Escape,
    Rule::ViaSpacing,
    Rule::MaskBridge,
];

/// Center a square copper region on the X axis using binary64 fixture data.
fn rectangle(x: f64, width: f64) -> crate::PcbRegion {
    polygons_to_profile(vec![rect_polygon([x, 0.0], [width, width], 0.0)], None)
}
/// Choose the native anchor independently of the square copper location.
fn feature(kind: CopperKind, x: Scalar, shape_x: f64, width: f64) -> CopperFeature {
    CopperFeature {
        layer: "F.Cu".into(),
        net: Some("PAD".into()),
        kind,
        location: [x, Scalar::zero()],
        region: rectangle(shape_x, width),
    }
}
/// Place an unnamed front pad at a native anchor with a qualifying square shape.
fn fiducial(x: Scalar) -> CopperFeature {
    let mut feature = feature(CopperKind::Pad, x, 0.0, 0.8);
    feature.net = None;
    feature
}
impl Rule {
    /// Lay out sixteen unit-pitch centers with distinct copper and the selected support.
    fn board(self, center: Scalar) -> BoardModel {
        let mut copper = (0..16)
            .map(|index| {
                feature(
                    CopperKind::Pad,
                    &center + Scalar::from(index) - scalar("7.5"),
                    f64::from(index) * 2.0,
                    0.2,
                )
            })
            .collect::<Vec<_>>();
        match self {
            Self::Fiducial => {
                copper.push(fiducial(&center - scalar("0.5")));
                copper.push(fiducial(&center + scalar("0.5")));
            }
            Self::Escape | Self::ViaSpacing => {
                copper.push(feature(CopperKind::Via, center + scalar("0.5"), 100.0, 0.2))
            }
            Self::MaskBridge => {}
        }
        BoardModel {
            source: "native dense cluster".into(),
            copper,
            drills: vec![],
            board_outline: None,
            panel_features: None,
        }
    }
    /// Remove required support or create coincident copper for the selected warning.
    fn bad_board(self, center: Scalar) -> BoardModel {
        let mut board = self.board(center);
        match self {
            Self::Fiducial | Self::Escape => board.copper.truncate(16),
            Self::ViaSpacing => board.copper[16].region = board.copper[0].region.clone(),
            Self::MaskBridge => board.copper[1].region = board.copper[0].region.clone(),
        }
        board
    }
    /// Run on all layers with a tenth-unit spacing rule for boundary checks.
    fn run(self, board: &BoardModel, pitch: &Scalar, radius: &Scalar) -> Vec<Violation> {
        match self {
            Self::Fiducial => local_fiducial_readiness(board, &[], pitch, radius),
            Self::Escape => dense_pad_escape_readiness(board, &[], pitch, radius),
            Self::ViaSpacing => dense_pad_via_spacing_readiness(
                board,
                &[],
                pitch,
                radius,
                &scalar("0.1"),
                &Scalar::zero(),
            ),
            Self::MaskBridge => dense_pad_mask_bridge_readiness(board, &[], pitch, &scalar("0.1")),
        }
    }
    /// Return the public check identifier expected on an ordinary warning.
    fn check(self) -> &'static str {
        match self {
            Self::Fiducial => "local-fiducial-readiness",
            Self::Escape => "dense-pad-escape-readiness",
            Self::ViaSpacing => "dense-pad-via-spacing-readiness",
            Self::MaskBridge => "dense-pad-mask-bridge-readiness",
        }
    }
}
/// Force a terminal sign refusal on the trigonometric identity for zero.
fn unknown_zero() -> Scalar {
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    crate::test_support::terminal_zero(&sine * &sine + &cosine * &cosine - Scalar::one())
}
/// Require exactly one explicit geometry uncertainty.
fn uncertain(findings: &[Violation]) {
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(findings[0].check, "geometry-uncertainty", "{findings:?}");
}
/// Apply the same projection and pitch controls to each rule.
macro_rules! cluster {
    ($name:ident, $rule:ident) => {
        /// Separate the three shared cases for this consumer.
        mod $name {
            use super::*;
            /// Large native anchors on a passing board need no finite markers.
            #[test]
            fn huge_centers_need_no_projection_for_a_passing_check() {
                let board = Rule::$rule.board(scalar("1e400"));
                assert!(
                    Rule::$rule
                        .run(&board, &Scalar::one(), &Scalar::one())
                        .is_empty()
                );
            }
            /// An undecidable pitch tie cannot certify a sparse group.
            #[test]
            fn unknown_pitch_cannot_become_a_sparse_cluster() {
                let board = Rule::$rule.bad_board(Scalar::zero());
                uncertain(&Rule::$rule.run(
                    &board,
                    &(Scalar::one() + unknown_zero()),
                    &Scalar::one(),
                ));
            }
            /// An unrepresentable warning location must yield a typed failure.
            #[test]
            fn required_large_report_marker_is_typed() {
                let board = Rule::$rule.bad_board(scalar("1e400"));
                uncertain(&Rule::$rule.run(&board, &Scalar::one(), &Scalar::one()));
            }
        }
    };
}
cluster!(fiducials, Fiducial);
cluster!(escape, Escape);
cluster!(via_spacing, ViaSpacing);
cluster!(mask_bridge, MaskBridge);

/// Distinguish successful clearance from a rule-specific finding on finite boards.
#[test]
fn finite_passes_and_findings_remain_distinct() {
    for rule in RULES {
        assert!(
            rule.run(&rule.board(Scalar::zero()), &Scalar::one(), &Scalar::one())
                .is_empty(),
            "{rule:?}"
        );
        let findings = rule.run(
            &rule.bad_board(Scalar::zero()),
            &Scalar::one(),
            &Scalar::one(),
        );
        assert_eq!(findings.len(), 1, "{rule:?}: {findings:?}");
        assert_eq!(findings[0].check, rule.check());
    }
}
/// A tie at the second target cannot certify an exact count of one.
#[test]
fn unknown_fiducial_radius_cannot_become_an_exact_count_of_one() {
    let mut board = Rule::Fiducial.board(Scalar::zero());
    board.copper[17].location[0] = Scalar::one();
    uncertain(&Rule::Fiducial.run(&board, &Scalar::one(), &(Scalar::one() + unknown_zero())));
}
/// An unresolved via-radius tie cannot establish missing escape support.
#[test]
fn unknown_escape_radius_cannot_become_absence() {
    let mut board = Rule::Escape.board(Scalar::zero());
    board.copper[16].location[0] = Scalar::one();
    uncertain(&Rule::Escape.run(&board, &Scalar::one(), &(Scalar::one() + unknown_zero())));
}
/// Uncertain via inclusion cannot excuse coincident copper.
#[test]
fn unknown_via_radius_cannot_suppress_close_copper() {
    let mut board = Rule::ViaSpacing.bad_board(Scalar::zero());
    board.copper[16].location[0] = Scalar::one();
    uncertain(&Rule::ViaSpacing.run(&board, &Scalar::one(), &(Scalar::one() + unknown_zero())));
}

/// Build a native axis-aligned rectangle with lower left corner at the origin.
fn native_rectangle(width: Scalar, height: Scalar) -> crate::PcbRegion {
    native_rectangle_at(Scalar::zero(), width, height)
}

/// Close four native line segments with the supplied X origin and spans.
fn native_rectangle_at(x: Scalar, width: Scalar, height: Scalar) -> crate::PcbRegion {
    use hypercurve::{Contour2, CurveRegion2, LineSeg2, Point2, Segment2};
    let points = [
        Point2::new(x.clone(), Scalar::zero()),
        Point2::new(&x + &width, Scalar::zero()),
        Point2::new(&x + width, height.clone()),
        Point2::new(x, height),
    ];
    let edges = points
        .iter()
        .cloned()
        .zip(points.iter().cloned().cycle().skip(1))
        .map(|(a, b)| Segment2::Line(LineSeg2::try_new(a, b).unwrap()))
        .collect();
    crate::PcbRegion::new(
        CurveRegion2::try_from_native_contours(vec![Contour2::try_new(edges).unwrap()], vec![])
            .unwrap(),
        None,
    )
}
/// Reject targets just below the minimum despite binary64 rounding.
#[test]
fn fiducial_minimum_dimension_is_native_below_a_float_ulp() {
    let mut board = Rule::Fiducial.board(Scalar::zero());
    for feature in &mut board.copper[16..] {
        feature.region = native_rectangle(scalar("0.5") - scalar("1e-50"), scalar("0.5"));
    }
    let findings = Rule::Fiducial.run(&board, &Scalar::one(), &Scalar::one());
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, Rule::Fiducial.check());
}
/// Preserve uncertainty at the inclusive lower dimension limit.
#[test]
fn unresolved_fiducial_dimension_is_not_selected_or_dropped() {
    let mut board = Rule::Fiducial.board(Scalar::zero());
    board.copper[16].region = native_rectangle(scalar("0.5") + unknown_zero(), scalar("0.5"));
    uncertain(&Rule::Fiducial.run(&board, &Scalar::one(), &Scalar::one()));
}
/// Do not reclassify a rejected source as ordinary component copper.
#[test]
fn failed_fiducial_source_cannot_become_an_ordinary_pad() {
    let mut board = Rule::Fiducial.board(Scalar::zero());
    board.copper[16].region = board.copper[16]
        .region
        .clone()
        .with_exact_construction_error("retained fiducial source failure");
    uncertain(&Rule::Fiducial.run(&board, &Scalar::one(), &Scalar::one()));
}
/// Propagate failure to establish the native target envelope.
#[test]
fn unknown_native_fiducial_bounds_are_required_evidence() {
    let mut board = Rule::Fiducial.board(Scalar::zero());
    board.copper[16].region = polygons_to_profile(
        vec![crate::bounds_regressions::uncertain_bounds_polygon()],
        None,
    );
    uncertain(&Rule::Fiducial.run(&board, &Scalar::one(), &Scalar::one()));
}
/// Retain all applicable candidates when the radius exceeds binary64 range.
#[test]
fn huge_search_radius_is_supported() {
    for rule in RULES {
        assert!(
            rule.run(
                &rule.board(Scalar::zero()),
                &Scalar::one(),
                &scalar("1e400")
            )
            .is_empty(),
            "{rule:?}"
        );
    }
}

/// Stop after two proved targets even if an earlier radius comparison failed.
#[test]
fn two_certified_fiducials_win_after_an_unknown_match() {
    let mut board = Rule::Fiducial.board(Scalar::zero());
    board.copper[16].location[0] = Scalar::one() + unknown_zero();
    board.copper.push(fiducial(scalar("-0.5")));
    assert!(
        Rule::Fiducial
            .run(&board, &Scalar::one(), &Scalar::one())
            .is_empty()
    );
}
/// A single certified alternative supplies the missing escape evidence.
#[test]
fn certified_escape_via_wins_after_an_unknown_match() {
    let mut board = Rule::Escape.board(Scalar::zero());
    board.copper[16].location[0] = Scalar::one() + unknown_zero();
    board
        .copper
        .push(feature(CopperKind::Via, scalar("0.5"), 100.0, 0.2));
    assert!(
        Rule::Escape
            .run(&board, &Scalar::one(), &Scalar::one())
            .is_empty()
    );
}
/// Exclude a back-layer target before asking for its unresolved proximity.
#[test]
fn other_layer_fiducial_does_not_require_a_matching_certificate() {
    let mut board = Rule::Fiducial.board(Scalar::zero());
    board.copper[16].location[0] = Scalar::one() + unknown_zero();
    board.copper[16].layer = "B.Cu".into();
    let findings = Rule::Fiducial.run(&board, &Scalar::one(), &Scalar::one());
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, Rule::Fiducial.check());
    assert!(
        findings[0]
            .message
            .as_deref()
            .unwrap()
            .contains("only 1 likely")
    );
}
/// Check aspect constraints even when equal extents cannot be ordered.
#[test]
fn fiducial_eligibility_needs_no_width_height_order() {
    let mut board = Rule::Fiducial.board(Scalar::zero());
    board.copper[16].region = native_rectangle(scalar("0.8") + unknown_zero(), scalar("0.8"));
    assert!(
        Rule::Fiducial
            .run(&board, &Scalar::one(), &Scalar::one())
            .is_empty()
    );
}
/// A known oversize height rules out a target despite an unresolved width.
#[test]
fn certified_fiducial_exclusion_wins_after_unknown_dimension() {
    let mut board = Rule::Fiducial.board(Scalar::zero());
    board.copper[16].region = native_rectangle(scalar("0.5") + unknown_zero(), Scalar::from(10));
    let findings = Rule::Fiducial.run(&board, &Scalar::one(), &Scalar::one());
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check, Rule::Fiducial.check());
}
/// Center-only pitch and support checks do not need named pad copper.
#[test]
fn unused_pad_shapes_do_not_override_center_matches() {
    for rule in [Rule::Fiducial, Rule::Escape] {
        let mut board = rule.board(Scalar::zero());
        for pad in &mut board.copper[..16] {
            pad.region = pad
                .region
                .clone()
                .with_exact_construction_error("unused pad shape");
        }
        assert!(rule.run(&board, &Scalar::one(), &Scalar::one()).is_empty());
    }
}
/// Qualify density from a certified pair without claiming a minimum pitch.
#[test]
fn a_dense_pitch_witness_survives_unknown_minimum_order() {
    for rule in RULES {
        let mut board = rule.bad_board(Scalar::zero());
        board.copper[0].location[0] += unknown_zero();
        let findings = rule.run(&board, &Scalar::from(2), &Scalar::one());
        assert_eq!(findings.len(), 1, "{rule:?}: {findings:?}");
        assert_eq!(findings[0].check, rule.check());
        assert!(
            findings[0]
                .message
                .as_deref()
                .unwrap()
                .contains("certified pitch")
        );
    }
}
/// Retain candidates with missing shape evidence for required gap queries.
#[test]
fn required_shape_failures_survive_candidate_scheduling() {
    for rule in [Rule::ViaSpacing, Rule::MaskBridge] {
        let mut board = rule.board(Scalar::zero());
        board.copper[0].region = board.copper[0]
            .region
            .clone()
            .with_exact_construction_error("required spacing shape");
        uncertain(&rule.run(&board, &Scalar::one(), &Scalar::one()));
    }
}
/// A proved bad pair survives refusal to establish the global minimum.
#[test]
fn certified_bad_pairs_survive_unavailable_optional_minima() {
    for rule in [Rule::ViaSpacing, Rule::MaskBridge] {
        let mut board = rule.bad_board(Scalar::zero());
        board.copper[2].region = board.copper[1].region.clone();
        if matches!(rule, Rule::ViaSpacing) {
            board.copper[1].region = board.copper[16].region.clone();
        }
        board.copper[0].region = board.copper[0]
            .region
            .clone()
            .with_exact_construction_error("optional minimum candidate");
        let findings = rule.run(&board, &Scalar::one(), &Scalar::one());
        assert_eq!(findings.len(), 1, "{rule:?}: {findings:?}");
        assert_eq!(findings[0].check, rule.check());
        assert!(
            findings[0]
                .message
                .as_deref()
                .unwrap()
                .contains("certified pad")
        );
    }
}
/// A valid empty shape contributes no candidate boundary distance.
#[test]
fn empty_shapes_are_not_failed_measurements() {
    for rule in [Rule::ViaSpacing, Rule::MaskBridge] {
        let mut board = rule.board(Scalar::zero());
        board.copper[0].region = crate::geometry::empty_profile(None);
        assert!(rule.run(&board, &Scalar::one(), &Scalar::one()).is_empty());
    }
}
/// Reject negative search radii without converting them to positive distances.
#[test]
fn negative_search_radius_cannot_become_a_positive_match() {
    for rule in [Rule::Fiducial, Rule::Escape, Rule::ViaSpacing] {
        let board = rule.board(Scalar::zero());
        let findings = rule.run(&board, &Scalar::one(), &Scalar::from(-1));
        if matches!(rule, Rule::ViaSpacing) {
            assert!(findings.is_empty());
        } else {
            assert_eq!(findings.len(), 1);
            assert_eq!(findings[0].check, rule.check());
        }
    }
}
/// A denied scope invalidates warm results and leaves a full retry possible.
#[test]
fn exhausted_warm_checks_retain_failure_and_retry() {
    let boards = RULES.map(|rule| rule.board(Scalar::zero()));
    for (rule, board) in RULES.into_iter().zip(&boards) {
        assert!(rule.run(board, &Scalar::one(), &Scalar::one()).is_empty());
    }
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for (rule, board) in RULES.into_iter().zip(&boards) {
                uncertain(&rule.run(board, &Scalar::one(), &Scalar::one()));
            }
        },
    );
    assert!(denied.result.is_err());
    for (rule, board) in RULES.into_iter().zip(&boards) {
        assert!(rule.run(board, &Scalar::one(), &Scalar::one()).is_empty());
    }
}
/// Do not publish a pass for an empty board after work denial.
#[test]
fn exhausted_empty_paths_retain_failure() {
    let mut board = Rule::Escape.board(Scalar::zero());
    board.copper.clear();
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for rule in RULES {
                uncertain(&rule.run(&board, &Scalar::zero(), &Scalar::zero()));
            }
        },
    );
    assert!(denied.result.is_err());
}
/// Keep identical serialized uncertainty under a surrounding preview policy.
#[test]
fn enclosing_preview_cannot_decide_unknown_pitch() {
    for rule in RULES {
        let board = rule.bad_board(Scalar::zero());
        let pitch = Scalar::one() + unknown_zero();
        let expected = serde_json::to_vec(&rule.run(&board, &pitch, &Scalar::one())).unwrap();
        let preview =
            hypercurve::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, || {
                let findings = rule.run(&board, &pitch, &Scalar::one());
                uncertain(&findings);
                serde_json::to_vec(&findings).unwrap()
            })
            .certified()
            .unwrap();
        assert_eq!(expected, preview, "{rule:?}");
    }
}
/// Require a blocking receipt attributed to the board for unavailable pitch.
#[test]
fn cluster_uncertainty_blocks_readiness_receipts() {
    use crate::Check;
    let checks = [
        Check::LocalFiducialReadiness,
        Check::DensePadEscapeReadiness,
        Check::DensePadViaSpacingReadiness,
        Check::DensePadMaskBridgeReadiness,
    ];
    for (rule, check) in RULES.into_iter().zip(checks) {
        let board = rule.bad_board(Scalar::zero());
        let mut findings = Vec::new();
        let coverage = crate::ReadinessRunner::new([check])
            .run(&mut findings, |_, sink| {
                sink.extend(rule.run(&board, &(Scalar::one() + unknown_zero()), &Scalar::one()));
                Ok::<_, std::convert::Infallible>(crate::CheckRunDisposition::Executed)
            })
            .unwrap();
        assert_eq!(
            coverage.checks[0].status,
            crate::CheckExecutionStatus::Uncertain
        );
        assert_eq!(coverage.blocking_count(), 1);
        assert_eq!(findings[0].layers, [board.source]);
    }
}
/// Keep source indices under unknown stored bounds, query bounds and huge radii.
#[test]
fn native_shape_index_retains_unavailable_enclosures_and_original_indices() {
    use super::spatial::NativeRegionSpatialIndex;
    let regions = [
        rectangle(0.0, 1.0),
        crate::geometry::empty_profile(None)
            .with_exact_construction_error("unavailable stored enclosure"),
        rectangle(100.0, 1.0),
    ];
    let index = NativeRegionSpatialIndex::new(&regions, &Scalar::zero()).unwrap();
    assert_eq!(
        index
            .candidates_near(&rectangle(0.5, 1.0), &Scalar::zero())
            .unwrap(),
        [0, 1]
    );
    assert_eq!(
        index.candidates_near(&regions[1], &Scalar::zero()).unwrap(),
        [0, 1, 2]
    );
    assert_eq!(
        index
            .candidates_near(&regions[0], &scalar("1e400"))
            .unwrap(),
        [0, 1, 2]
    );
    assert_eq!(
        index.later_candidates_near(1, &Scalar::zero()).unwrap(),
        [2]
    );
}
/// Wide grid cells should not force boundary queries for provably remote neighbors.
#[test]
fn native_shape_index_rejects_separated_boxes_in_a_shared_cell() {
    let regions = [rectangle(1., 1.), rectangle(3., 1.), rectangle(5., 1.)];
    let index = super::spatial::NativeRegionSpatialIndex::new(&regions, &10.into()).unwrap();
    assert_eq!(index.later_candidates_near(0, &1.into()).unwrap(), [1]);
    assert_eq!(
        index.later_candidates_near(0, &scalar("1e400")).unwrap(),
        [1, 2]
    );
}

/// Check candidate inclusion against native axis gaps at unit and large scales.
#[test]
fn native_shape_index_keeps_exact_closed_contacts_across_scales() {
    use super::spatial::NativeRegionSpatialIndex;
    let regions = [
        rectangle(0.0, 1.0),
        rectangle(1.0, 1.0),
        rectangle(1.0_f64.next_up(), 1.0),
        rectangle(1.0_f64.next_down(), 1.0),
        native_rectangle_at(scalar("1e20"), Scalar::one(), Scalar::one()),
        native_rectangle_at(scalar("1e20") + Scalar::one(), Scalar::one(), Scalar::one()),
    ];
    let index = NativeRegionSpatialIndex::new(&regions, &Scalar::zero()).unwrap();
    for radius in [Scalar::zero(), scalar("0.125"), scalar("1e30")] {
        for (left, region) in regions.iter().enumerate() {
            let bounds = region.try_native_bounds().unwrap().unwrap();
            let candidates = index.candidates_near(region, &radius).unwrap();
            let later = index.later_candidates_near(left, &radius).unwrap();
            assert!(candidates.windows(2).all(|pair| pair[0] < pair[1]));
            for (right, other) in regions.iter().enumerate() {
                let other_bounds = other.try_native_bounds().unwrap().unwrap();
                let overlaps = (0..2).all(|axis| {
                    crate::scalar::try_compare(&(&bounds[axis + 2] + &radius), &other_bounds[axis])
                        .unwrap()
                        .is_ge()
                        && crate::scalar::try_compare(
                            &(&other_bounds[axis + 2] + &radius),
                            &bounds[axis],
                        )
                        .unwrap()
                        .is_ge()
                });
                if overlaps {
                    assert!(candidates.contains(&right), "left={left}, right={right}");
                    if left < right {
                        assert!(later.contains(&right), "left={left}, right={right}");
                    }
                }
            }
        }
    }
}

mod assembly;

/// A marker outside the report range on B.Cu cannot erase the
/// independently reportable F.Cu cluster, even with cross-layer vias.
#[test]
fn dense_independent_layer_survives_marker_failure() {
    for rule in RULES {
        let mut board = rule.bad_board(Scalar::zero());
        for mut item in rule.bad_board(scalar("1e400")).copper {
            item.layer = "B.Cu".into();
            board.copper.push(item);
        }
        let findings = rule.run(&board, &Scalar::one(), &Scalar::one());
        assert_eq!(findings.len(), 2, "{rule:?}: {findings:?}");
        uncertain(&findings[..1]);
        assert_eq!(findings[0].layers, [board.source]);
        assert_eq!(findings[1].check, rule.check());
        assert_eq!(findings[1].layers[0], "F.Cu");
        assert_eq!(findings[1].locations.last(), Some(&[0.0, 0.0]));
    }
}

/// An unresolved role affects the layer mean. Suppress the apparent
/// zero count on that layer only, keeping the other layer's evidence.
#[test]
fn dense_independent_registration_excludes_ambiguous_layer() {
    let mut board = Rule::Fiducial.bad_board(0.into());
    let mut back = board.copper.clone();
    let mut target = fiducial(0.into());
    target.region = native_rectangle(scalar("0.5") + unknown_zero(), scalar("0.5"));
    back.push(target);
    for pad in &mut back {
        pad.layer = "B.Cu".into();
    }
    board.copper.extend(back);
    let findings = Rule::Fiducial.run(&board, &Scalar::one(), &Scalar::one());
    assert_eq!(findings.len(), 2, "{findings:?}");
    uncertain(&findings[..1]);
    assert_eq!(findings[1].check, Rule::Fiducial.check());
    assert_eq!(findings[1].layers, ["F.Cu"]);
}

/// An unresolved search-radius tie between two eligible vias must
/// preserve both witnessed shortfalls in source order.
#[test]
fn dense_independent_vias_survive_unknown_search_radius() {
    let mut board = Rule::ViaSpacing.bad_board(0.into());
    for x in [Scalar::one() + unknown_zero(), scalar("-0.5")] {
        let mut via = board.copper[16].clone();
        via.location[0] = x;
        board.copper.push(via);
    }
    let findings = Rule::ViaSpacing.run(&board, &Scalar::one(), &Scalar::one());
    assert_eq!(findings.len(), 3, "{findings:?}");
    uncertain(&findings[1..2]);
    for (i, x) in [(0, 0.5), (2, -0.5)] {
        assert_eq!(findings[i].check, Rule::ViaSpacing.check());
        assert_eq!(findings[i].locations[1], [x, 0.0]);
    }
}
